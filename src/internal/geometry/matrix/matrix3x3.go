package matrix

import "github.com/pheno-master/recon3d/src/internal/geometry/vector"

type Matrix3x3 [9]float64

func (m Matrix3x3) Multiply(other Matrix3x3) Matrix3x3 {
	return Matrix3x3{}
}

func (m Matrix3x3) MultiplyVector(vector vector.Vector) vector.Vector {
	return nil
}

func (m Matrix3x3) Transpose() Matrix3x3 {
	return Matrix3x3{}
}

func (m Matrix3x3) Inverse() (Matrix3x3, bool) {
	return Matrix3x3{}, false
}

func (m Matrix3x3) TransformPoint(point vector.Vector) vector.Vector {
	return nil
}

func (m Matrix3x3) Rotation() Matrix3x3 {
	return Matrix3x3{}
}

func (m Matrix3x3) Translation() vector.Vector {
	return nil
}

func (m Matrix3x3) RigigInverse() Matrix3x3 {
	return Matrix3x3{}
}
