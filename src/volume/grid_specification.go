package volume

import (
	"math"

	"github.com/pheno-master/gomvs/src/geometry/aabb"
	"github.com/pheno-master/gomvs/src/geometry/vector"
)

// GridSpecification is a regular voxel grid in the world frame. Voxel (i, j, k)
// covers [Origin + (i, j, k) * VoxelSize, Origin + (i+1, j+1, k+1) * VoxelSize).
type GridSpecification struct {
	Origin    vector.Vector3D
	VoxelSize float64
	NX        int
	NY        int
	NZ        int
}

// SpecificationFromAABB returns the smallest grid of voxels of the given size
// that covers the box, starting at the box's minimum corner.
func SpecificationFromAABB(b aabb.AABB, voxel float64) GridSpecification {
	size := b.Size()

	return GridSpecification{
		Origin:    b.Minimum,
		VoxelSize: voxel,
		NX:        max(1, int(math.Ceil(size.X/voxel))),
		NY:        max(1, int(math.Ceil(size.Y/voxel))),
		NZ:        max(1, int(math.Ceil(size.Z/voxel))),
	}
}

// VoxelCount is the number of voxels in the grid.
func (g GridSpecification) VoxelCount() int {
	return g.NX * g.NY * g.NZ
}

func (g GridSpecification) Index(i, j, k int) int {
	return i + j*g.NX + k*g.NX*g.NY
}

// Coordinates is the inverse of Index.
func (g GridSpecification) Coordinates(index int) (i, j, k int) {
	return index % g.NX, (index / g.NX) % g.NY, index / (g.NX * g.NY)
}

// Center returns the world position of the centre of voxel (i, j, k).
func (g GridSpecification) Center(i, j, k int) vector.Vector3D {
	return vector.Vector3D{
		X: g.Origin.X + (float64(i)+0.5)*g.VoxelSize,
		Y: g.Origin.Y + (float64(j)+0.5)*g.VoxelSize,
		Z: g.Origin.Z + (float64(k)+0.5)*g.VoxelSize,
	}
}

// WorldToVoxel returns the voxel that holds p. ok is false if p is outside the grid.
func (g GridSpecification) WorldToVoxel(p vector.Vector3D) (i, j, k int, ok bool) {
	i = int(math.Floor((p.X - g.Origin.X) / g.VoxelSize))
	j = int(math.Floor((p.Y - g.Origin.Y) / g.VoxelSize))
	k = int(math.Floor((p.Z - g.Origin.Z) / g.VoxelSize))
	ok = i >= 0 && j >= 0 && k >= 0 && i < g.NX && j < g.NY && k < g.NZ

	return i, j, k, ok
}

// Bounds is the box covered by the grid.
func (g GridSpecification) Bounds() aabb.AABB {
	return aabb.AABB{
		Minimum: g.Origin,
		Maximum: g.Origin.Add(vector.Vector3D{
			X: float64(g.NX) * g.VoxelSize,
			Y: float64(g.NY) * g.VoxelSize,
			Z: float64(g.NZ) * g.VoxelSize,
		}),
	}
}
