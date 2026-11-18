package volume

import (
	"github.com/pheno-master/recon3d/src/internal/geometry/aabb"
	"github.com/pheno-master/recon3d/src/internal/geometry/vector"
)

type GridSpecification struct {
	Origin    vector.Vector
	VoxelSize float64
	NX        int
	NY        int
	NZ        int
}

func SpecificationFromAABB(b aabb.AABB, voxel float64) GridSpecification {
	return GridSpecification{}
}

func (g GridSpecification) Index(i, j, k int) int {
	return i + j*g.NX + k*g.NX*g.NY
}

func (g GridSpecification) Center(i, j, k int) vector.Vector {
	return nil
}

func (g GridSpecification) WorldToVoxel(p vector.Vector) (i, j, k int, ok bool) {
	return 0, 0, 0, false
}
