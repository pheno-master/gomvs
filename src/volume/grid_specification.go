package volume

import (
	"github.com/pheno-master/recon3d/src/geometry/aabb"
	"github.com/pheno-master/recon3d/src/geometry/vector"
)

type GridSpecification struct {
	Origin    vector.Vector3D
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

func (g GridSpecification) Center(i, j, k int) vector.Vector3D {
	return vector.Vector3D{}
}

func (g GridSpecification) WorldToVoxel(p vector.Vector3D) (i, j, k int, ok bool) {
	return 0, 0, 0, false
}
