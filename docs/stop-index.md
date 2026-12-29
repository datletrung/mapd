# Building the ZoomPilot stop index on WSL

The stop index is generated separately from the compact offline road tiles used
on the comma. This branch's disk-backed mapd generator retains the OSM way tags,
geometry-aligned way node IDs, and tagged traffic-control nodes in its extended
offline tile output. That extended output is an intermediate build input only.

## Build workflow

1. Build the extended offline map tiles from the desired OSM PBF using this
   `disk-backed-offline-generation` mapd branch on WSL.
2. Run the index builder from the mapd repository, using the generated extended
   tile directory as input:

   ```bash
   python3 scripts/build_stop_index.py \
     --map-root /path/to/extended/offline \
     --index-root /path/to/output/offline_stop_index
   ```

   Run it in the ZoomPilot Python environment where `pycapnp` is installed.

3. Transfer only the generated `offline_stop_index` directory to the comma,
   placing it beside the compact `offline` map directory:

   ```text
   /data/media/0/osm/offline/
   /data/media/0/osm/offline_stop_index/
   ```

The extended source tiles are not required on the comma. The road renderer uses
the original compact mapd v1.12.0 tile format. The runtime index reader checks
the SQLite format version, not the compact tile size or modification time.

## Index contents

Each SQLite database mirrors one 0.25-degree source tile. Its cells contain
zlib-compressed JSON holding traffic signals, stop signs, give-way nodes,
crossings, stop-line ways, nearby drivable roads, and road topology.

The way node IDs come from `Way.metadata.node_ids`, which preserves every OSM
way vertex. They must not be reconstructed from the tagged-node list: that list
contains only tagged traffic-control nodes and omits ordinary geometry nodes.

The builder stores a source-tile fingerprint so rerunning it after an OSM tile
changes automatically rebuilds the matching database. Runtime version
compatibility is represented by the leading index version (`4`), independent
of the compact road tiles installed on the comma.
