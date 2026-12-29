#!/usr/bin/env python3
"""Build ZoomPilot's compact-cell OSM stop index from mapd's extended offline tiles.

Run this on a desktop/WSL machine after generating the extended offline tiles with
this mapd fork. Only the resulting *_stop_index directory is needed on the comma.
"""
import argparse
import json
import math
import os
import sqlite3
import sys
import time
import zlib
from collections import defaultdict
from pathlib import Path

try:
  import capnp
except ImportError as exc:
  raise SystemExit("pycapnp is required; run this from the ZoomPilot Python environment") from exc

INDEX_VERSION = 4
CELL = 0.005
KEEP_RADIUS = 2
NON_DRIVABLE = {
  "footway", "path", "cycleway", "steps", "pedestrian", "bridleway",
  "construction", "proposed", "platform",
}


def cell(longitude, latitude):
  return math.floor(longitude / CELL), math.floor(latitude / CELL)


def cells_between(lon0, lat0, lon1, lat1):
  (i0, j0), (i1, j1) = cell(lon0, lat0), cell(lon1, lat1)
  return (
    (i, j)
    for i in range(i0, i1 + 1)
    for j in range(j0, j1 + 1)
  )


def source_stamp(source):
  stat = source.stat()
  return f"{INDEX_VERSION}:{stat.st_size}:{stat.st_mtime_ns}"


def index_is_current(database, stamp):
  if not database.is_file():
    return False
  try:
    connection = sqlite3.connect(f"{database.as_uri()}?mode=ro", uri=True)
    try:
      return connection.execute("SELECT stamp FROM meta").fetchone() == (stamp,)
    finally:
      connection.close()
  except sqlite3.Error:
    return False


def annotate_road_topology(roads, features):
  """Persist shared OSM-node relationships needed for off-way signal matching."""
  ways_by_node = defaultdict(set)

  for road in roads:
    way_id = road["id"]
    for node_id in road.get("node_ids", ()):
      if node_id is not None:
        ways_by_node[node_id].add(way_id)

  for road in roads:
    way_id = road["id"]
    coordinates = road["coordinates"]
    junctions = {}
    for index, (node_id, coordinate) in enumerate(zip(road.get("node_ids", ()), coordinates)):
      if node_id is None:
        continue
      connected = ways_by_node.get(node_id, set()) - {way_id}
      if connected:
        junctions[node_id] = {
          "node_id": node_id,
          "longitude": float(coordinate[0]),
          "latitude": float(coordinate[1]),
          "way_ids": sorted(connected),
          "vertex_index": index,
        }
    road["junctions"] = list(junctions.values())

  for feature in features:
    feature_id = feature.get("id")
    way_ids = sorted(ways_by_node.get(feature_id, ()))
    feature["way_ids"] = way_ids
    feature["intersection_ids"] = [feature_id] if len(way_ids) > 1 else []

  return roads, features


def decode_tile(schema, source):
  offline = schema.Offline.from_bytes_packed(
    source.read_bytes(),
    traversal_limit_in_words=2**62,
  )
  roads, features = [], []

  for way in offline.ways:
    if len(way.nodes) < 2:
      continue
    try:
      metadata = json.loads(str(way.metadata)) if way.metadata else {}
      tags = metadata.get("tags", {})
      node_ids = metadata.get("node_ids", [])
    except (TypeError, ValueError, AttributeError):
      raise ValueError(f"{source.name}: invalid metadata on way {way.id}")

    coordinates = [(float(node.longitude), float(node.latitude)) for node in way.nodes]
    if not all(-180 <= x <= 180 and -90 <= y <= 90 for x, y in coordinates):
      continue
    if len(node_ids) != len(coordinates):
      raise ValueError(
        f"{source.name}: way {way.id} has {len(coordinates)} coordinates "
        f"but {len(node_ids)} geometry node IDs; regenerate mapd source tiles"
      )
    node_ids = [int(node_id) for node_id in node_ids]

    longitudes, latitudes = zip(*coordinates, strict=True)
    stop_line = tags.get("road_marking") == "stop_line"
    highway = tags.get("highway")
    drivable = bool(highway) and highway not in NON_DRIVABLE

    if stop_line:
      features.append({
        "kind": "stop_line",
        "id": int(way.id),
        "tags": tags,
        "coordinates": coordinates,
        "longitude": sum(longitudes) / len(longitudes),
        "latitude": sum(latitudes) / len(latitudes),
      })

    if drivable:
      roads.append({
        "seq": len(roads),
        "id": int(way.id),
        "highway": highway,
        "tags": tags,
        "node_ids": node_ids,
        "coordinates": coordinates,
        "bbox": (
          min(longitudes), min(latitudes),
          max(longitudes), max(latitudes),
        ),
      })

  for node in offline.nodes:
    try:
      tags = json.loads(str(node.tags)) if node.tags else {}
    except (TypeError, ValueError):
      continue

    kind = tags.get("highway")
    if kind not in ("traffic_signals", "stop", "give_way", "crossing"):
      if tags.get("railway") != "level_crossing":
        continue
      kind = "level_crossing"

    longitude = float(node.longitude)
    latitude = float(node.latitude)
    features.append({
      "kind": kind,
      "id": int(node.id),
      "tags": tags,
      "longitude": longitude,
      "latitude": latitude,
      "coordinates": [(longitude, latitude)],
    })

  annotate_road_topology(roads, features)
  return roads, features


def build_tile(schema, source, database):
  stamp = source_stamp(source)
  roads, features = decode_tile(schema, source)
  south, west, north, east = (float(value) for value in source.name.split("_"))

  cells = defaultdict(lambda: ([], []))
  active = set()
  for feature in features:
    i, j = cell(feature["longitude"], feature["latitude"])
    cells[i, j][1].append(feature)
    active.update(
      (i + di, j + dj)
      for di in range(-KEEP_RADIUS, KEEP_RADIUS + 1)
      for dj in range(-KEEP_RADIUS, KEEP_RADIUS + 1)
    )

  margin = KEEP_RADIUS * CELL

  def near_edge(i, j):
    x, y = i * CELL, j * CELL
    return not (
      west + margin <= x <= east - margin - CELL
      and south + margin <= y <= north - margin - CELL
    )

  for road in roads:
    touched = set()
    for (x0, y0), (x1, y1) in zip(
      road["coordinates"], road["coordinates"][1:], strict=False,
    ):
      touched.update(cells_between(
        min(x0, x1), min(y0, y1),
        max(x0, x1), max(y0, y1),
      ))
    for key in touched:
      if key in active or near_edge(*key):
        cells[key][0].append(road)

  database.parent.mkdir(parents=True, exist_ok=True)
  temporary = database.with_suffix(".tmp")
  temporary.unlink(missing_ok=True)
  connection = sqlite3.connect(temporary)
  try:
    connection.execute("PRAGMA journal_mode=OFF")
    connection.execute("PRAGMA synchronous=OFF")
    connection.execute("CREATE TABLE meta (stamp TEXT)")
    connection.execute(
      "CREATE TABLE cells (i INTEGER, j INTEGER, data BLOB, PRIMARY KEY (i, j))",
    )
    connection.execute("INSERT INTO meta VALUES (?)", (stamp,))
    connection.executemany(
      "INSERT INTO cells VALUES (?, ?, ?)",
      (
        (
          i, j,
          zlib.compress(
            json.dumps(data, separators=(",", ":")).encode("utf-8"),
            1,
          ),
        )
        for (i, j), data in cells.items()
      ),
    )
    connection.commit()
  finally:
    connection.close()
  os.replace(temporary, database)


def _init_worker(schema_path):
  """Load pycapnp schema once in each worker process."""
  global _WORKER_SCHEMA
  _WORKER_SCHEMA = capnp.load(schema_path)


def _build_one_tile(source_text, map_root_text, index_root_text, force):
  """Build or skip one tile. Called in a worker process."""
  source = Path(source_text)
  map_root = Path(map_root_text)
  index_root = Path(index_root_text)
  database = (
    index_root
    / source.relative_to(map_root).with_name(source.name + ".db")
  )

  stamp = source_stamp(source)
  if not force and index_is_current(database, stamp):
    return "current"

  build_tile(_WORKER_SCHEMA, source, database)
  return "built"


def main():
  parser = argparse.ArgumentParser(
    description="Build the ZoomPilot SQLite stop index from mapd extended offline tiles.",
  )
  parser.add_argument(
    "--map-root", required=True, type=Path,
    help="Root of the extended offline map tiles generated by this mapd fork.",
  )
  parser.add_argument(
    "--index-root", type=Path,
    help="Output index directory (default: sibling named <map-root>_stop_index).",
  )
  parser.add_argument(
    "--force", action="store_true",
    help="Rebuild every database even when its source tile fingerprint is unchanged.",
  )
  parser.add_argument(
    "--workers", type=int, default=2,
    help="Number of tile-building processes (default: 2; use 1 for sequential processing).",
  )
  args = parser.parse_args()

  if args.workers < 1:
    parser.error("--workers must be at least 1")

  map_root = args.map_root.expanduser().resolve()
  index_root = (
    args.index_root.expanduser().resolve()
    if args.index_root else map_root.parent / f"{map_root.name}_stop_index"
  )
  if not map_root.is_dir():
    raise SystemExit(f"map root does not exist: {map_root}")

  sources = [
    path for path in sorted(map_root.glob("*/*/*"))
    if len(path.name.split("_")) == 4
  ]
  total = len(sources)
  workers = min(args.workers, total) if total else 0
  built = skipped = failed = completed = 0
  started = time.monotonic()
  print(f"stop-index: input={map_root}", flush=True)
  print(f"stop-index: output={index_root}", flush=True)
  print(f"stop-index: tiles={total}; workers={workers}", flush=True)

  if total:
    # Use the Python-compatible copy of the mapd Cap'n Proto schema. The Go
    # source schema imports /go.capnp, which is not part of the pycapnp runtime.
    # Each process loads it once in its initializer; schema objects are not pickled.
    schema_path = str(Path(__file__).resolve().with_name("offline_map.capnp"))

    from concurrent.futures import ProcessPoolExecutor, as_completed

    with ProcessPoolExecutor(
      max_workers=workers,
      initializer=_init_worker,
      initargs=(schema_path,),
    ) as executor:
      futures = {
        executor.submit(
          _build_one_tile,
          str(source),
          str(map_root),
          str(index_root),
          args.force,
        ): source
        for source in sources
      }

      for future in as_completed(futures):
        source = futures[future]
        try:
          result = future.result()
          if result == "built":
            built += 1
          else:
            skipped += 1
        except Exception as exc:
          failed += 1
          print(f"stop-index: FAILED {source}: {exc}", file=sys.stderr, flush=True)
        finally:
          completed += 1

        if completed == 1 or completed % 10 == 0 or completed == total:
          print(
            f"stop-index: {completed}/{total}; built={built}; current={skipped}; failed={failed}",
            flush=True,
          )

  elapsed = time.monotonic() - started
  print(
    f"stop-index: finished; total={total}; built={built}; current={skipped}; "
    f"failed={failed}; elapsed={elapsed:.1f}s",
    flush=True,
  )
  if failed:
    raise SystemExit(1)


if __name__ == "__main__":
  main()
