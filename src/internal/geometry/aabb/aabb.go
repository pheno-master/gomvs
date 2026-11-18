package aabb

import "github.com/pheno-master/recon3d/src/internal/geometry/vector"

type AABB struct {
	Min vector.Vector
	Max vector.Vector
}

func (a AABB) Contains(other vector.Vector) bool {
	return false
}

func (a AABB) Corners() [8]vector.Vector {
	return [8]vector.Vector{}
}
