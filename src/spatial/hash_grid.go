package spatial

import "github.com/pheno-master/recon3d/src/geometry/vector"

type HashGrid struct{}

func NewHashGrid(points []vector.Vector3D, cellSize float64) *HashGrid {
	return nil
}

func (h *HashGrid) KNearest(point vector.Vector3D, k int, out []int) []int {
	return nil
}
