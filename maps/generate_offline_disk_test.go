package maps

import (
	"testing"

	"github.com/paulmach/osm"
)

func TestResolveOfflineWaySegmentsSplitsAtMissingNodes(t *testing.T) {
	way := &osm.Way{
		ID: osm.WayID(3870143),
		Nodes: []osm.WayNode{
			{ID: osm.NodeID(1)},
			{ID: osm.NodeID(2)},
			{ID: osm.NodeID(3)},
			{ID: osm.NodeID(4)},
			{ID: osm.NodeID(5)},
		},
	}
	coordinates := map[int64]offlineNodeCoordinate{
		1: {ID: 1, Lat: 45.0, Lon: -75.0},
		2: {ID: 2, Lat: 45.1, Lon: -75.1},
		4: {ID: 4, Lat: 45.3, Lon: -75.3},
		5: {ID: 5, Lat: 45.4, Lon: -75.4},
	}

	segments, missing, discarded, err := resolveOfflineWaySegments(way, func(id int64) (offlineNodeCoordinate, bool) {
		coordinate, ok := coordinates[id]
		return coordinate, ok
	})
	if err != nil {
		t.Fatalf("resolveOfflineWaySegments returned error: %v", err)
	}
	if missing != 1 {
		t.Fatalf("missing references = %d; want 1", missing)
	}
	if discarded != 0 {
		t.Fatalf("discarded fragments = %d; want 0", discarded)
	}
	if len(segments) != 2 {
		t.Fatalf("segments = %d; want 2", len(segments))
	}

	wantIDs := [][]int64{{1, 2}, {4, 5}}
	for i, segment := range segments {
		if segment.ID != int64(way.ID) {
			t.Errorf("segment %d ID = %d; want original way ID %d", i, segment.ID, way.ID)
		}
		if len(segment.Nodes) != len(wantIDs[i]) {
			t.Fatalf("segment %d node count = %d; want %d", i, len(segment.Nodes), len(wantIDs[i]))
		}
		for j, node := range segment.Nodes {
			if int64(node.ID) != wantIDs[i][j] {
				t.Errorf("segment %d node %d ID = %d; want %d", i, j, node.ID, wantIDs[i][j])
			}
			if node.Latitude == 0 && node.Longitude == 0 {
				t.Errorf("segment %d node %d has unresolved zero coordinates", i, j)
			}
		}
	}
}

func TestResolveOfflineWaySegmentsDiscardsSingleNodeFragments(t *testing.T) {
	way := &osm.Way{
		ID: osm.WayID(99),
		Nodes: []osm.WayNode{
			{ID: osm.NodeID(1)},
			{ID: osm.NodeID(2)},
			{ID: osm.NodeID(3)},
			{ID: osm.NodeID(4)},
			{ID: osm.NodeID(5)},
		},
	}
	coordinates := map[int64]offlineNodeCoordinate{
		2: {ID: 2, Lat: 45.1, Lon: -75.1},
		4: {ID: 4, Lat: 45.3, Lon: -75.3},
	}

	segments, missing, discarded, err := resolveOfflineWaySegments(way, func(id int64) (offlineNodeCoordinate, bool) {
		coordinate, ok := coordinates[id]
		return coordinate, ok
	})
	if err != nil {
		t.Fatalf("resolveOfflineWaySegments returned error: %v", err)
	}
	if missing != 3 {
		t.Fatalf("missing references = %d; want 3", missing)
	}
	if discarded != 2 {
		t.Fatalf("discarded fragments = %d; want 2", discarded)
	}
	if len(segments) != 0 {
		t.Fatalf("segments = %d; want 0", len(segments))
	}
}
