package maps

import (
	"bufio"
	"bytes"
	"container/list"
	"context"
	"encoding/binary"
	"encoding/gob"
	"fmt"
	"io"
	"log/slog"
	"math"
	"os"
	"path/filepath"
	"runtime"

	"github.com/paulmach/osm"
	"github.com/paulmach/osm/osmpbf"
	"pfeifer.dev/mapd/cereal/offline"
	m "pfeifer.dev/mapd/math"
	ms "pfeifer.dev/mapd/settings"
)

const (
	offlineGroupDegrees  = float64(ms.GroupAreaBoxDegrees)
	offlineTilesPerGroup = int(ms.GroupAreaBoxDegrees / ms.AreaBoxDegrees)
	maxOpenSpoolFiles    = 48
	maxSpoolRecordSize   = 512 << 20
)

type offlineGroupKey struct {
	lat int
	lon int
}

// offlineSpoolWay is a gob-safe representation of TmpWay. math.Position
// intentionally keeps its coordinate fields private, so the bounds are stored
// as scalar values and reconstructed when a group is read.
type offlineSpoolWay struct {
	Name, Ref, Hazard                                                            string
	MaxSpeed, MaxSpeedForward, MaxSpeedBackward, MaxSpeedAdvisory                float64
	Lanes                                                                        uint8
	MinLat, MinLon, MaxLat, MaxLon                                               float64
	OneWay                                                                       bool
	HighwayClass                                                                 offline.HighwayClass
	Nodes                                                                        []TmpNode
	Tags                                                                         map[string]string
	ID                                                                           int64
	MaxSpeedConditional, MaxSpeedForwardConditional, MaxSpeedBackwardConditional string
}

type offlineSpoolRecord struct {
	Way  *offlineSpoolWay
	Node *TmpNodeFeature
}

func offlineWayWithBounds(way *osm.Way) TmpWay {
    tmpWay := offlineWay(way)

    minLat, minLon := math.MaxFloat64, math.MaxFloat64
    maxLat, maxLon := -math.MaxFloat64, -math.MaxFloat64

    for _, node := range way.Nodes {
        minLat = math.Min(minLat, node.Lat)
        minLon = math.Min(minLon, node.Lon)
        maxLat = math.Max(maxLat, node.Lat)
        maxLon = math.Max(maxLon, node.Lon)
    }

    tmpWay.Box = m.Box{
        MinPos: m.NewPosition(minLat, minLon),
        MaxPos: m.NewPosition(maxLat, maxLon),
    }

    return tmpWay
}

func makeOfflineSpoolWay(way TmpWay) *offlineSpoolWay {
	return &offlineSpoolWay{
		Name: way.Name, Ref: way.Ref, Hazard: way.Hazard,
		MaxSpeed: way.MaxSpeed, MaxSpeedForward: way.MaxSpeedForward,
		MaxSpeedBackward: way.MaxSpeedBackward, MaxSpeedAdvisory: way.MaxSpeedAdvisory,
		Lanes:  way.Lanes,
		MinLat: way.Box.MinPos.Lat(), MinLon: way.Box.MinPos.Lon(),
		MaxLat: way.Box.MaxPos.Lat(), MaxLon: way.Box.MaxPos.Lon(),
		OneWay: way.OneWay, HighwayClass: way.HighwayClass,
		Nodes: way.Nodes, Tags: way.Tags, ID: way.ID,
		MaxSpeedConditional:         way.MaxSpeedConditional,
		MaxSpeedForwardConditional:  way.MaxSpeedForwardConditional,
		MaxSpeedBackwardConditional: way.MaxSpeedBackwardConditional,
	}
}

func (way *offlineSpoolWay) toTmpWay() TmpWay {
	return TmpWay{
		Name: way.Name, Ref: way.Ref, Hazard: way.Hazard,
		MaxSpeed: way.MaxSpeed, MaxSpeedForward: way.MaxSpeedForward,
		MaxSpeedBackward: way.MaxSpeedBackward, MaxSpeedAdvisory: way.MaxSpeedAdvisory,
		Lanes: way.Lanes,
		Box: m.Box{
			MinPos: m.NewPosition(way.MinLat, way.MinLon),
			MaxPos: m.NewPosition(way.MaxLat, way.MaxLon),
		},
		OneWay: way.OneWay, HighwayClass: way.HighwayClass,
		Nodes: way.Nodes, Tags: way.Tags, ID: way.ID,
		MaxSpeedConditional:         way.MaxSpeedConditional,
		MaxSpeedForwardConditional:  way.MaxSpeedForwardConditional,
		MaxSpeedBackwardConditional: way.MaxSpeedBackwardConditional,
	}
}

type offlineSpoolHandle struct {
	key    offlineGroupKey
	file   *os.File
	writer *bufio.Writer
	lru    *list.Element
}

// offlineRegionSpool keeps the PBF scan bounded in memory. Records are written
// independently so files can be evicted and reopened without maintaining gob
// encoder state across file handles.
type offlineRegionSpool struct {
	dir  string
	max  int
	open map[offlineGroupKey]*offlineSpoolHandle
	lru  list.List
}

func newOfflineRegionSpool(dir string, maxOpen int) *offlineRegionSpool {
	return &offlineRegionSpool{
		dir:  dir,
		max:  maxOpen,
		open: make(map[offlineGroupKey]*offlineSpoolHandle),
	}
}

func (s *offlineRegionSpool) path(key offlineGroupKey) string {
	return filepath.Join(s.dir, fmt.Sprintf("%d_%d.gob", key.lat, key.lon))
}

func (s *offlineRegionSpool) get(key offlineGroupKey) (*offlineSpoolHandle, error) {
	if handle, ok := s.open[key]; ok {
		s.lru.MoveToFront(handle.lru)
		return handle, nil
	}

	if len(s.open) >= s.max {
		oldest := s.lru.Back()
		if oldest != nil {
			if err := s.closeHandle(oldest.Value.(*offlineSpoolHandle)); err != nil {
				return nil, err
			}
		}
	}

	file, err := os.OpenFile(s.path(key), os.O_CREATE|os.O_WRONLY|os.O_APPEND, 0o644)
	if err != nil {
		return nil, fmt.Errorf("open spool for group %d/%d: %w", key.lat, key.lon, err)
	}
	handle := &offlineSpoolHandle{
		key:    key,
		file:   file,
		writer: bufio.NewWriterSize(file, 256*1024),
	}
	handle.lru = s.lru.PushFront(handle)
	s.open[key] = handle
	return handle, nil
}

func (s *offlineRegionSpool) closeHandle(handle *offlineSpoolHandle) error {
	if handle == nil {
		return nil
	}
	var firstErr error
	if err := handle.writer.Flush(); err != nil {
		firstErr = err
	}
	if err := handle.file.Close(); err != nil && firstErr == nil {
		firstErr = err
	}
	delete(s.open, handle.key)
	if handle.lru != nil {
		s.lru.Remove(handle.lru)
	}
	return firstErr
}

func (s *offlineRegionSpool) append(key offlineGroupKey, record offlineSpoolRecord) error {
	var encoded bytes.Buffer
	if err := gob.NewEncoder(&encoded).Encode(record); err != nil {
		return fmt.Errorf("encode spool record: %w", err)
	}
	if encoded.Len() > maxSpoolRecordSize {
		return fmt.Errorf("spool record too large: %d bytes", encoded.Len())
	}

	handle, err := s.get(key)
	if err != nil {
		return err
	}
	var header [4]byte
	binary.LittleEndian.PutUint32(header[:], uint32(encoded.Len()))
	if _, err := handle.writer.Write(header[:]); err != nil {
		return err
	}
	if _, err := handle.writer.Write(encoded.Bytes()); err != nil {
		return err
	}
	return nil
}

func (s *offlineRegionSpool) close() error {
	var firstErr error
	for _, handle := range s.open {
		if err := s.closeHandle(handle); err != nil && firstErr == nil {
			firstErr = err
		}
	}
	return firstErr
}

func offlineGroupBox(key offlineGroupKey) m.Box {
	return m.Box{
		MinPos: m.NewPosition(float64(key.lat), float64(key.lon)),
		MaxPos: m.NewPosition(float64(key.lat)+offlineGroupDegrees, float64(key.lon)+offlineGroupDegrees),
	}
}

func offlineGroupRange(minimum, maximum, origin float64, maxIndex int) (int, int) {
	first := int(math.Floor(minimum / offlineGroupDegrees))
	last := int(math.Floor(maximum / offlineGroupDegrees))
	first = max(first, int(origin/offlineGroupDegrees))
	last = min(last, maxIndex)
	return first, last
}

func offlineGroupsForWay(way TmpWay, overlap float64) []offlineGroupKey {
	minLat := way.Box.MinPos.Lat() - math.Abs(overlap) - ms.AreaBoxDegrees
	maxLat := way.Box.MaxPos.Lat() + math.Abs(overlap) + ms.AreaBoxDegrees
	minLon := way.Box.MinPos.Lon() - math.Abs(overlap) - ms.AreaBoxDegrees
	maxLon := way.Box.MaxPos.Lon() + math.Abs(overlap) + ms.AreaBoxDegrees
	firstLat, lastLat := offlineGroupRange(minLat, maxLat, -90, 44)
	firstLon, lastLon := offlineGroupRange(minLon, maxLon, -180, 89)

	keys := make([]offlineGroupKey, 0, 4)
	for lat := firstLat; lat <= lastLat; lat++ {
		for lon := firstLon; lon <= lastLon; lon++ {
			key := offlineGroupKey{lat: lat * int(offlineGroupDegrees), lon: lon * int(offlineGroupDegrees)}
			groupBox := offlineGroupBox(key)
			if way.Box.Overlapping(groupBox.Overlap(overlap)) {
				keys = append(keys, key)
			}
		}
	}
	return keys
}

func offlineGroupsForNode(node TmpNodeFeature, overlap float64) []offlineGroupKey {
	position := m.NewPosition(node.Latitude, node.Longitude)
	if math.IsNaN(node.Latitude) || math.IsNaN(node.Longitude) ||
		node.Latitude < -90 || node.Latitude > 90 ||
		node.Longitude < -180 || node.Longitude > 180 {
		return nil
	}
	firstLat, lastLat := offlineGroupRange(node.Latitude-math.Abs(overlap)-ms.AreaBoxDegrees, node.Latitude+math.Abs(overlap)+ms.AreaBoxDegrees, -90, 44)
	firstLon, lastLon := offlineGroupRange(node.Longitude-math.Abs(overlap)-ms.AreaBoxDegrees, node.Longitude+math.Abs(overlap)+ms.AreaBoxDegrees, -180, 89)

	keys := make([]offlineGroupKey, 0, 2)
	for lat := firstLat; lat <= lastLat; lat++ {
		for lon := firstLon; lon <= lastLon; lon++ {
			key := offlineGroupKey{lat: lat * int(offlineGroupDegrees), lon: lon * int(offlineGroupDegrees)}
			groupBox := offlineGroupBox(key)
			groupOverlapBox := groupBox.Overlap(overlap)
			if groupOverlapBox.PosInside(position) {
				keys = append(keys, key)
			}
		}
	}
	return keys
}

func readOfflineGroup(path string) ([]TmpWay, []TmpNodeFeature, error) {
	file, err := os.Open(path)
	if err != nil {
		return nil, nil, err
	}
	defer file.Close()

	reader := bufio.NewReaderSize(file, 256*1024)
	ways := make([]TmpWay, 0, 4096)
	nodes := make([]TmpNodeFeature, 0, 256)
	var header [4]byte

	for {
		_, err := io.ReadFull(reader, header[:])
		if err == io.EOF {
			break
		}
		if err != nil {
			return nil, nil, fmt.Errorf("read spool record header: %w", err)
		}
		size := binary.LittleEndian.Uint32(header[:])
		if size == 0 || size > maxSpoolRecordSize {
			return nil, nil, fmt.Errorf("invalid spool record size %d in %s", size, path)
		}
		data := make([]byte, int(size))
		if _, err := io.ReadFull(reader, data); err != nil {
			return nil, nil, fmt.Errorf("read spool record: %w", err)
		}
		var record offlineSpoolRecord
		if err := gob.NewDecoder(bytes.NewReader(data)).Decode(&record); err != nil {
			return nil, nil, fmt.Errorf("decode spool record: %w", err)
		}
		switch {
		case record.Way != nil:
			ways = append(ways, record.Way.toTmpWay())
		case record.Node != nil:
			nodes = append(nodes, *record.Node)
		default:
			return nil, nil, fmt.Errorf("empty spool record in %s", path)
		}
	}
	return ways, nodes, nil
}

func offlineTileBox(key offlineGroupKey, tileLat, tileLon int) m.Box {
	minLat := float64(key.lat) + float64(tileLat)*ms.AreaBoxDegrees
	minLon := float64(key.lon) + float64(tileLon)*ms.AreaBoxDegrees
	return m.Box{
		MinPos: m.NewPosition(minLat, minLon),
		MaxPos: m.NewPosition(minLat+ms.AreaBoxDegrees, minLon+ms.AreaBoxDegrees),
	}
}

func offlineGroupKeysForBox(box m.Box) []offlineGroupKey {
	firstLat := int(math.Floor(box.MinPos.Lat() / offlineGroupDegrees))
	lastLat := int(math.Floor(box.MaxPos.Lat() / offlineGroupDegrees))
	firstLon := int(math.Floor(box.MinPos.Lon() / offlineGroupDegrees))
	lastLon := int(math.Floor(box.MaxPos.Lon() / offlineGroupDegrees))
	firstLat, lastLat = max(firstLat, -45), min(lastLat, 44)
	firstLon, lastLon = max(firstLon, -90), min(lastLon, 89)

	keys := make([]offlineGroupKey, 0, (lastLat-firstLat+1)*(lastLon-firstLon+1))
	for lat := firstLat; lat <= lastLat; lat++ {
		for lon := firstLon; lon <= lastLon; lon++ {
			keys = append(keys, offlineGroupKey{lat: lat * int(offlineGroupDegrees), lon: lon * int(offlineGroupDegrees)})
		}
	}
	return keys
}

func writeOfflineGroup(s OfflineSettings, key offlineGroupKey, ways []TmpWay, nodes []TmpNodeFeature) {
	overlapBox := s.Box.Overlap(s.Overlap)

	for i := 0; i < offlineTilesPerGroup; i++ {
		for j := 0; j < offlineTilesPerGroup; j++ {
			area := Area{Box: offlineTileBox(key, i, j)}
			if !overlapBox.Contains(area.Box) {
				continue
			}
			if !overlapBox.Overlapping(area.Box) && !s.GenerateEmptyFiles {
				continue
			}
			for _, way := range ways {
				if way.Box.Overlapping(area.Box.Overlap(s.Overlap)) {
					area.Ways = append(area.Ways, way)
				}
			}
			for _, node := range nodes {
				position := m.NewPosition(node.Latitude, node.Longitude)
				tileOverlapBox := area.Box.Overlap(s.Overlap)
				if tileOverlapBox.PosInside(position) {
					area.Nodes = append(area.Nodes, node)
				}
			}
			writeArea(s, area)
		}
	}
}

// resolveOfflineWaySegments resolves the nodes in an OSM way and splits geometry at
// missing references. It never joins coordinates across a gap. Segments retain the
// source way ID and tags; their geometry-aligned node IDs are serialized separately.
func resolveOfflineWaySegments(way *osm.Way, lookup func(int64) (offlineNodeCoordinate, bool)) ([]TmpWay, int, int, error) {
	segments := make([]TmpWay, 0, 1)
	segmentNodes := make([]osm.WayNode, 0, len(way.Nodes))
	missingNodes := 0
	discardedFragments := 0

	flush := func() error {
		if len(segmentNodes) < 2 {
			if len(segmentNodes) > 0 {
				discardedFragments++
			}
			segmentNodes = segmentNodes[:0]
			return nil
		}

		segmentWay := *way
		segmentWay.Nodes = append([]osm.WayNode(nil), segmentNodes...)
		resolved := offlineWayWithBounds(&segmentWay)
		if !validOfflineWayGeometry(resolved) {
			return fmt.Errorf("way %d produced invalid geometry segment", way.ID)
		}
		segments = append(segments, resolved)
		segmentNodes = segmentNodes[:0]
		return nil
	}

	for _, node := range way.Nodes {
		coordinate, found := lookup(int64(node.ID))
		if !found {
			missingNodes++
			if err := flush(); err != nil {
				return nil, missingNodes, discardedFragments, err
			}
			continue
		}
		node.Lat = coordinate.Lat
		node.Lon = coordinate.Lon
		segmentNodes = append(segmentNodes, node)
	}
	if err := flush(); err != nil {
		return nil, missingNodes, discardedFragments, err
	}

	return segments, missingNodes, discardedFragments, nil
}

// GenerateOfflineDisk performs one PBF scan, spools features to disk by 2-degree
// archive group, then loads and serializes one group at a time. Peak RAM is
// therefore bounded by the largest 2-degree region rather than all of Canada.
func GenerateOfflineDisk(s OfflineSettings) error {
	if s.InputFile == "" || s.OutputDirectory == "" {
		return fmt.Errorf("input file and output directory are required")
	}
	if ms.AreaBoxDegrees <= 0 || ms.GroupAreaBoxDegrees <= 0 ||
		int(ms.GroupAreaBoxDegrees/ms.AreaBoxDegrees) == 0 {
		return fmt.Errorf("invalid offline tile/group dimensions")
	}
	if err := os.MkdirAll(s.OutputDirectory, 0o775); err != nil {
		return fmt.Errorf("create offline output directory: %w", err)
	}

	spoolDir, err := os.MkdirTemp("", "mapd-offline-spool-*")
	if err != nil {
		return fmt.Errorf("create temporary spool directory: %w", err)
	}
	defer os.RemoveAll(spoolDir)

	spool := newOfflineRegionSpool(spoolDir, maxOpenSpoolFiles)
	spoolClosed := false
	defer func() {
		if !spoolClosed {
			if err := spool.close(); err != nil {
				slog.Warn("failed to close offline spool", "error", err)
			}
		}
	}()

	indexPath, scannedNodes, err := buildOfflineNodeIndex(s.InputFile, spoolDir, spool, s)
	if err != nil {
		return fmt.Errorf("build disk-backed OSM node index: %w", err)
	}
	nodeIndex, err := openOfflineNodeIndex(indexPath)
	if err != nil {
		return fmt.Errorf("open disk-backed OSM node index: %w", err)
	}
	defer nodeIndex.close()

	file, err := os.Open(s.InputFile)
	if err != nil {
		return fmt.Errorf("reopen PBF %s for way scan: %w", s.InputFile, err)
	}
	workers := min(runtime.GOMAXPROCS(-1), 4)
	if workers < 1 {
		workers = 1
	}
	scanner := osmpbf.New(context.Background(), file, workers)
	scanner.SkipRelations = true

	slog.Info("Resolving way geometry from disk-backed node index", "input", s.InputFile, "indexed_nodes", nodeIndex.count())
	var scannedWays uint64
	var emittedSegments uint64
	var affectedWays uint64
	var missingNodeReferences uint64
	var discardedFragments uint64
	for scanner.Scan() {
		object, ok := scanner.Object().(*osm.Way)
		if !ok || len(object.Nodes) < 2 {
			continue
		}
		scannedWays++

		segments, missingNodes, discarded, err := resolveOfflineWaySegments(object, nodeIndex.lookup)
		if err != nil {
			_ = scanner.Close()
			_ = file.Close()
			return fmt.Errorf("resolve way %d geometry: %w", object.ID, err)
		}
		if missingNodes > 0 {
			affectedWays++
			missingNodeReferences += uint64(missingNodes)
			discardedFragments += uint64(discarded)
			if affectedWays <= 20 {
				slog.Warn("Way geometry split around missing OSM nodes",
					"way_id", object.ID,
					"missing_node_references", missingNodes,
					"valid_segments", len(segments),
					"discarded_fragments", discarded,
				)
			}
		}

		for _, way := range segments {
			keys := offlineGroupsForWay(way, s.Overlap)
			if emittedSegments < 10 {
				slog.Info("Resolved way diagnostic",
					"id", way.ID,
					"nodes", len(way.Nodes),
					"min_lat", way.Box.MinPos.Lat(),
					"min_lon", way.Box.MinPos.Lon(),
					"max_lat", way.Box.MaxPos.Lat(),
					"max_lon", way.Box.MaxPos.Lon(),
					"groups", keys,
				)
			}
			for _, key := range keys {
				if err := spool.append(key, offlineSpoolRecord{Way: makeOfflineSpoolWay(way)}); err != nil {
					_ = scanner.Close()
					_ = file.Close()
					return fmt.Errorf("spool way %d: %w", way.ID, err)
				}
			}
			emittedSegments++
		}
		if scannedWays%1_000_000 == 0 {
			slog.Info("Way scan progress", "ways", scannedWays, "geometry_segments", emittedSegments,
				"ways_with_missing_nodes", affectedWays, "missing_node_references", missingNodeReferences)
		}
	}
	scanErr := scanner.Err()
	closeScanErr := scanner.Close()
	closeFileErr := file.Close()
	if scanErr != nil {
		return fmt.Errorf("scan ways from PBF: %w", scanErr)
	}
	if closeScanErr != nil {
		return fmt.Errorf("close PBF way scanner: %w", closeScanErr)
	}
	if closeFileErr != nil {
		return fmt.Errorf("close PBF way file: %w", closeFileErr)
	}
	if err := spool.close(); err != nil {
		return fmt.Errorf("flush temporary spool: %w", err)
	}
	spoolClosed = true

	slog.Info("PBF scan complete", "ways", scannedWays, "geometry_segments", emittedSegments, "ways_with_missing_nodes", affectedWays, "missing_node_references", missingNodeReferences, "discarded_single_node_fragments", discardedFragments, "osm_nodes_indexed", scannedNodes, "geometry_nodes_indexed", nodeIndex.count())
	overlapBox := s.Box.Overlap(s.Overlap)
	groupKeys := offlineGroupKeysForBox(overlapBox)
	slog.Info("Writing offline archive groups", "groups", len(groupKeys))

	for index, key := range groupKeys {
		path := spool.path(key)
		ways, nodes := []TmpWay(nil), []TmpNodeFeature(nil)
		if _, err := os.Stat(path); err == nil {
			ways, nodes, err = readOfflineGroup(path)
			if err != nil {
				return fmt.Errorf("load archive group %d/%d: %w", key.lat, key.lon, err)
			}
			slog.Info("Loaded spool group",
 				"group", fmt.Sprintf("%d/%d", key.lat, key.lon),
				"ways", len(ways),
				"nodes", len(nodes),
			)
		} else if !os.IsNotExist(err) {
			return fmt.Errorf("stat archive group %d/%d: %w", key.lat, key.lon, err)
		}
		writeOfflineGroup(s, key, ways, nodes)
		if (index+1)%25 == 0 || index+1 == len(groupKeys) {
			slog.Info("Offline generation progress", "groups_written", index+1, "groups_total", len(groupKeys), "ways_in_group", len(ways), "nodes_in_group", len(nodes))
		}
	}

	output, err := os.Open(s.OutputDirectory)
	if err != nil {
		return fmt.Errorf("open output directory for sync: %w", err)
	}
	syncErr := output.Sync()
	closeErr := output.Close()
	if syncErr != nil {
		return fmt.Errorf("sync output directory: %w", syncErr)
	}
	if closeErr != nil {
		return fmt.Errorf("close output directory: %w", closeErr)
	}

	slog.Info("Done generating disk-backed offline map")
	return nil
}
