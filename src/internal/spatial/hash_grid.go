package spatial

import "github.com/pheno-master/recon3d/src/internal/geometry/vector"

type HashGrid struct{}

func NewHashGrid(points []vector.Vector, cellSize float64) *HashGrid {
	return nil
}

func (h *HashGrid) KNearest(point vector.Vector, k int, out []int) []int {
	return nil
}
