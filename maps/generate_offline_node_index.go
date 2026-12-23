package maps

import (
	"bufio"
	"container/heap"
	"context"
	"encoding/binary"
	"fmt"
	"io"
	"log/slog"
	"math"
	"os"
	"path/filepath"
	"runtime"
	"sort"

	"github.com/edsrzf/mmap-go"
	"github.com/paulmach/osm"
	"github.com/paulmach/osm/osmpbf"
)

const (
	offlineNodeCoordinateRecordSize = 24
	offlineNodeSortChunkSize        = 1_000_000
)

type offlineNodeCoordinate struct {
	ID  int64
	Lat float64
	Lon float64
}

type offlineNodeRun struct {
	file   *os.File
	reader *bufio.Reader
	value  offlineNodeCoordinate
}

type offlineNodeRunHeap []*offlineNodeRun

func (h offlineNodeRunHeap) Len() int           { return len(h) }
func (h offlineNodeRunHeap) Less(i, j int) bool { return h[i].value.ID < h[j].value.ID }
func (h offlineNodeRunHeap) Swap(i, j int)      { h[i], h[j] = h[j], h[i] }
func (h *offlineNodeRunHeap) Push(value any)    { *h = append(*h, value.(*offlineNodeRun)) }
func (h *offlineNodeRunHeap) Pop() any {
	old := *h
	value := old[len(old)-1]
	*h = old[:len(old)-1]
	return value
}

func writeOfflineNodeCoordinate(writer io.Writer, coordinate offlineNodeCoordinate) error {
	var record [offlineNodeCoordinateRecordSize]byte
	binary.LittleEndian.PutUint64(record[0:8], uint64(coordinate.ID))
	binary.LittleEndian.PutUint64(record[8:16], math.Float64bits(coordinate.Lat))
	binary.LittleEndian.PutUint64(record[16:24], math.Float64bits(coordinate.Lon))
	_, err := writer.Write(record[:])
	return err
}

func readOfflineNodeCoordinate(reader io.Reader) (offlineNodeCoordinate, error) {
	var record [offlineNodeCoordinateRecordSize]byte
	if _, err := io.ReadFull(reader, record[:]); err != nil {
		return offlineNodeCoordinate{}, err
	}
	return offlineNodeCoordinate{
		ID:  int64(binary.LittleEndian.Uint64(record[0:8])),
		Lat: math.Float64frombits(binary.LittleEndian.Uint64(record[8:16])),
		Lon: math.Float64frombits(binary.LittleEndian.Uint64(record[16:24])),
	}, nil
}

func writeOfflineNodeSortRun(dir string, runNumber int, coordinates []offlineNodeCoordinate) (string, error) {
	sort.Slice(coordinates, func(i, j int) bool {
		return coordinates[i].ID < coordinates[j].ID
	})
	path := filepath.Join(dir, fmt.Sprintf("nodes-%06d.bin", runNumber))
	file, err := os.Create(path)
	if err != nil {
		return "", err
	}
	writer := bufio.NewWriterSize(file, 1<<20)
	for _, coordinate := range coordinates {
		if err := writeOfflineNodeCoordinate(writer, coordinate); err != nil {
			_ = file.Close()
			return "", fmt.Errorf("write node sort run: %w", err)
		}
	}
	if err := writer.Flush(); err != nil {
		_ = file.Close()
		return "", err
	}
	if err := file.Close(); err != nil {
		return "", err
	}
	return path, nil
}

func mergeOfflineNodeSortRuns(runPaths []string, outputPath string) error {
	runs := make(offlineNodeRunHeap, 0, len(runPaths))
	for _, path := range runPaths {
		file, err := os.Open(path)
		if err != nil {
			for _, run := range runs {
				_ = run.file.Close()
			}
			return err
		}
		run := &offlineNodeRun{file: file, reader: bufio.NewReaderSize(file, 256*1024)}
		coordinate, err := readOfflineNodeCoordinate(run.reader)
		if err == nil {
			run.value = coordinate
			runs = append(runs, run)
		} else {
			_ = file.Close()
			if err != io.EOF {
				for _, openRun := range runs {
					_ = openRun.file.Close()
				}
				return fmt.Errorf("read node sort run %s: %w", path, err)
			}
		}
	}
	heap.Init(&runs)

	output, err := os.Create(outputPath)
	if err != nil {
		for _, run := range runs {
			_ = run.file.Close()
		}
		return err
	}
	writer := bufio.NewWriterSize(output, 4<<20)
	var previousID int64
	var havePrevious bool
	for len(runs) > 0 {
		run := heap.Pop(&runs).(*offlineNodeRun)
		if havePrevious && run.value.ID == previousID {
			_ = output.Close()
			for _, openRun := range runs {
				_ = openRun.file.Close()
			}
			_ = run.file.Close()
			return fmt.Errorf("duplicate OSM node ID %d in PBF", run.value.ID)
		}
		if err := writeOfflineNodeCoordinate(writer, run.value); err != nil {
			_ = output.Close()
			_ = run.file.Close()
			for _, openRun := range runs {
				_ = openRun.file.Close()
			}
			return fmt.Errorf("write merged node index: %w", err)
		}
		previousID, havePrevious = run.value.ID, true

		next, readErr := readOfflineNodeCoordinate(run.reader)
		if readErr == nil {
			run.value = next
			heap.Push(&runs, run)
		} else {
			_ = run.file.Close()
			if readErr != io.EOF {
				_ = output.Close()
				for _, openRun := range runs {
					_ = openRun.file.Close()
				}
				return fmt.Errorf("read node sort run: %w", readErr)
			}
		}
	}
	if err := writer.Flush(); err != nil {
		_ = output.Close()
		return err
	}
	return output.Close()
}

// buildOfflineNodeIndex performs the node pass, spools tagged traffic-control
// nodes, externally sorts coordinates in bounded chunks, and merges them into
// a fixed-record index suitable for memory-mapped binary search.
func buildOfflineNodeIndex(inputFile, workDir string, spool *offlineRegionSpool, settings OfflineSettings) (string, uint64, error) {
	runDir := filepath.Join(workDir, "node-runs")
	if err := os.MkdirAll(runDir, 0o755); err != nil {
		return "", 0, err
	}
	defer os.RemoveAll(runDir)

	file, err := os.Open(inputFile)
	if err != nil {
		return "", 0, fmt.Errorf("open PBF for node scan: %w", err)
	}
	workers := min(runtime.GOMAXPROCS(-1), 4)
	if workers < 1 {
		workers = 1
	}
	scanner := osmpbf.New(context.Background(), file, workers)
	scanner.SkipRelations = true

	coordinates := make([]offlineNodeCoordinate, 0, offlineNodeSortChunkSize)
	runPaths := make([]string, 0, 32)
	var scannedNodes uint64
	flushRun := func() error {
		if len(coordinates) == 0 {
			return nil
		}
		path, err := writeOfflineNodeSortRun(runDir, len(runPaths), coordinates)
		if err != nil {
			return err
		}
		runPaths = append(runPaths, path)
		coordinates = make([]offlineNodeCoordinate, 0, offlineNodeSortChunkSize)
		return nil
	}

	for scanner.Scan() {
		node, ok := scanner.Object().(*osm.Node)
		if !ok {
			continue
		}
		coordinates = append(coordinates, offlineNodeCoordinate{ID: int64(node.ID), Lat: node.Lat, Lon: node.Lon})
		scannedNodes++

		if feature, tagged := offlineNode(node); tagged {
			for _, key := range offlineGroupsForNode(feature, settings.Overlap) {
				if err := spool.append(key, offlineSpoolRecord{Node: &feature}); err != nil {
					_ = scanner.Close()
					_ = file.Close()
					return "", scannedNodes, fmt.Errorf("spool tagged node %d: %w", node.ID, err)
				}
			}
		}
		if len(coordinates) >= offlineNodeSortChunkSize {
			if err := flushRun(); err != nil {
				_ = scanner.Close()
				_ = file.Close()
				return "", scannedNodes, err
			}
		}
		if scannedNodes%5_000_000 == 0 {
			slog.Info("Node index scan progress", "nodes", scannedNodes, "sort_runs", len(runPaths))
		}
	}
	scanErr := scanner.Err()
	closeScanErr := scanner.Close()
	closeFileErr := file.Close()
	if scanErr != nil {
		return "", scannedNodes, fmt.Errorf("scan PBF nodes: %w", scanErr)
	}
	if closeScanErr != nil {
		return "", scannedNodes, fmt.Errorf("close PBF node scanner: %w", closeScanErr)
	}
	if closeFileErr != nil {
		return "", scannedNodes, fmt.Errorf("close PBF node file: %w", closeFileErr)
	}
	if err := flushRun(); err != nil {
		return "", scannedNodes, err
	}
	if len(runPaths) == 0 {
		return "", 0, fmt.Errorf("PBF contains no OSM nodes")
	}

	indexPath := filepath.Join(workDir, "node-coordinates.idx")
	if err := mergeOfflineNodeSortRuns(runPaths, indexPath); err != nil {
		return "", scannedNodes, fmt.Errorf("merge node coordinate index: %w", err)
	}
	info, err := os.Stat(indexPath)
	if err != nil {
		return "", scannedNodes, err
	}
	if info.Size()%offlineNodeCoordinateRecordSize != 0 {
		return "", scannedNodes, fmt.Errorf("node index has invalid size %d", info.Size())
	}
	slog.Info("Disk-backed OSM node index ready", "nodes", scannedNodes, "bytes", info.Size(), "sort_runs", len(runPaths))
	return indexPath, scannedNodes, nil
}

type offlineMappedNodeIndex struct {
	file  *os.File
	data  mmap.MMap
	countValue int
}

func openOfflineNodeIndex(path string) (*offlineMappedNodeIndex, error) {
	file, err := os.Open(path)
	if err != nil {
		return nil, err
	}
	info, err := file.Stat()
	if err != nil {
		_ = file.Close()
		return nil, err
	}
	if info.Size() == 0 || info.Size()%offlineNodeCoordinateRecordSize != 0 {
		_ = file.Close()
		return nil, fmt.Errorf("invalid node index size %d", info.Size())
	}
	if info.Size() > int64(int(^uint(0)>>1)) {
		_ = file.Close()
		return nil, fmt.Errorf("node index is too large to memory-map on this architecture: %d bytes", info.Size())
	}
	data, err := mmap.Map(file, mmap.RDONLY, 0)
	if err != nil {
		_ = file.Close()
		return nil, fmt.Errorf("memory-map node index: %w", err)
	}
	return &offlineMappedNodeIndex{file: file, data: data, countValue: len(data) / offlineNodeCoordinateRecordSize}, nil
}

func (index *offlineMappedNodeIndex) count() int {
	return index.countValue
}

func (index *offlineMappedNodeIndex) lookup(id int64) (offlineNodeCoordinate, bool) {
	low, high := 0, index.countValue
	for low < high {
		middle := low + (high-low)/2
		offset := middle * offlineNodeCoordinateRecordSize
		foundID := int64(binary.LittleEndian.Uint64(index.data[offset : offset+8]))
		if foundID < id {
			low = middle + 1
		} else {
			high = middle
		}
	}
	if low >= index.countValue {
		return offlineNodeCoordinate{}, false
	}
	offset := low * offlineNodeCoordinateRecordSize
	if int64(binary.LittleEndian.Uint64(index.data[offset:offset+8])) != id {
		return offlineNodeCoordinate{}, false
	}
	return offlineNodeCoordinate{
		ID:  id,
		Lat: math.Float64frombits(binary.LittleEndian.Uint64(index.data[offset+8 : offset+16])),
		Lon: math.Float64frombits(binary.LittleEndian.Uint64(index.data[offset+16 : offset+24])),
	}, true
}

func (index *offlineMappedNodeIndex) close() {
	if index == nil {
		return
	}
	if index.data != nil {
		_ = index.data.Unmap()
	}
	if index.file != nil {
		_ = index.file.Close()
	}
}

func validOfflineWayGeometry(way TmpWay) bool {
	if len(way.Nodes) < 2 {
		return false
	}
	for _, node := range way.Nodes {
		if math.IsNaN(node.Latitude) || math.IsInf(node.Latitude, 0) ||
			math.IsNaN(node.Longitude) || math.IsInf(node.Longitude, 0) ||
			node.Latitude < -90 || node.Latitude > 90 ||
			node.Longitude < -180 || node.Longitude > 180 {
			return false
		}
	}
	return true
}
