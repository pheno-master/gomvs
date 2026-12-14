package aabb

import (
	"math"

	"github.com/pheno-master/recon3d/src/geometry/vector"
)

type AABB struct {
	Minimum vector.Vector3D
	Maximum vector.Vector3D
}

func EmptyAABB() AABB {
	inf := math.Inf(1)

	return AABB{
		Minimum: vector.Vector3D{X: inf, Y: inf, Z: inf},
		Maximum: vector.Vector3D{X: -inf, Y: -inf, Z: -inf},
	}
}

// Contains reports whether point lies inside the box (borders included).
func (a AABB) Contains(point vector.Vector3D) bool {
	insideX := point.X >= a.Minimum.X && point.X <= a.Maximum.X
	insideY := point.Y >= a.Minimum.Y && point.Y <= a.Maximum.Y
	insideZ := point.Z >= a.Minimum.Z && point.Z <= a.Maximum.Z

	return insideX && insideY && insideZ
}

// Extend returns the smallest box that holds both a and point.
func (a AABB) Extend(point vector.Vector3D) AABB {
	return AABB{
		Minimum: a.Minimum.Minimum(point),
		Maximum: a.Maximum.Maximum(point),
	}
}

func (a AABB) Center() vector.Vector3D {
	return a.Minimum.Add(a.Maximum).Scale(0.5)
}

func (a AABB) Size() vector.Vector3D {
	return a.Maximum.Subtract(a.Minimum)
}

func (a AABB) Valid() bool {
	validX := a.Minimum.X <= a.Maximum.X
	validY := a.Minimum.Y <= a.Maximum.Y
	validZ := a.Minimum.Z <= a.Maximum.Z

	return validX && validY && validZ
}

func (a AABB) Corners() [8]vector.Vector3D {
	var c [8]vector.Vector3D

	for i := 0; i < 8; i++ {
		p := a.Minimum

		if i&1 != 0 {
			p.X = a.Maximum.X
		}

		if i&2 != 0 {
			p.Y = a.Maximum.Y
		}

		if i&4 != 0 {
			p.Z = a.Maximum.Z
		}

		c[i] = p
	}

	return c
}

func (a AABB) Edges() [12][2]int {
	return [12][2]int{
		{0, 1}, {2, 3}, {4, 5}, {6, 7}, // along X
		{0, 2}, {1, 3}, {4, 6}, {5, 7}, // along Y
		{0, 4}, {1, 5}, {2, 6}, {3, 7}, // along Z
	}
}
