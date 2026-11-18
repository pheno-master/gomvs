package matrix

import "github.com/pheno-master/recon3d/src/internal/geometry/vector"

type Matrix interface {
	Multiply(other Matrix) Matrix
	MultiplyVector(vector vector.Vector) vector.Vector
	Transpose() Matrix
	Inverse() (Matrix, bool)
	TransformPoint(point vector.Vector) vector.Vector
	Rotation() Matrix
	Translation() vector.Vector
	RigigInverse() Matrix
}
