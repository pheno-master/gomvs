package spatial

import (
	"math"
	"sort"

	"github.com/pheno-master/gomvs/src/geometry/vector"
)

// maximumSearchShells bounds the nearest-neighbour search: points further than
// this many cells away are not found.
const maximumSearchShells = 32

type cellKey [3]int

// HashGrid buckets points into cubic cells for fast neighbour queries.
type HashGrid struct {
	points   []vector.Vector3D
	cellSize float64
	cells    map[cellKey][]int
}

// NewHashGrid indexes points with cells of the given size. A cell size close to
// the typical neighbour distance gives the fastest queries.
func NewHashGrid(points []vector.Vector3D, cellSize float64) *HashGrid {
	h := &HashGrid{
		points:   points,
		cellSize: cellSize,
		cells:    make(map[cellKey][]int, len(points)/4+1),
	}

	for i, p := range points {
		key := h.key(p)
		h.cells[key] = append(h.cells[key], i)
	}

	return h
}

func (h *HashGrid) key(p vector.Vector3D) cellKey {
	return cellKey{
		int(math.Floor(p.X / h.cellSize)),
		int(math.Floor(p.Y / h.cellSize)),
		int(math.Floor(p.Z / h.cellSize)),
	}
}

type candidate struct {
	index    int
	distance float64
}

// KNearest returns the indices of the k points closest to point, nearest
// first (the point itself is included if it is in the grid). out is reused to
// avoid allocations. Fewer than k indices are returned if there are fewer
// points within maximumSearchShells cells.
func (h *HashGrid) KNearest(point vector.Vector3D, k int, out []int) []int {
	out = out[:0]
	if k <= 0 || len(h.points) == 0 {
		return out
	}

	centre := h.key(point)
	var found []candidate

	for shell := 0; shell <= maximumSearchShells; shell++ {
		h.visitShell(centre, shell, func(index int) {
			found = append(found, candidate{index: index, distance: h.points[index].Distance(point)})
		})

		if len(found) < k {
			continue
		}

		sort.Slice(found, func(a, b int) bool { return found[a].distance < found[b].distance })
		found = found[:k]

		// Every point not yet visited is at least shell cells away.
		if found[k-1].distance <= float64(shell)*h.cellSize {
			break
		}
	}

	sort.Slice(found, func(a, b int) bool { return found[a].distance < found[b].distance })
	for i := 0; i < len(found) && i < k; i++ {
		out = append(out, found[i].index)
	}

	return out
}

// visitShell calls visit for every point in the cells exactly shell cells
// (Chebyshev distance) from centre.
func (h *HashGrid) visitShell(centre cellKey, shell int, visit func(index int)) {
	for dz := -shell; dz <= shell; dz++ {
		for dy := -shell; dy <= shell; dy++ {
			for dx := -shell; dx <= shell; dx++ {
				if max(abs(dx), abs(dy), abs(dz)) != shell {
					continue
				}

				for _, index := range h.cells[cellKey{centre[0] + dx, centre[1] + dy, centre[2] + dz}] {
					visit(index)
				}
			}
		}
	}
}

func abs(x int) int {
	if x < 0 {
		return -x
	}

	return x
}
