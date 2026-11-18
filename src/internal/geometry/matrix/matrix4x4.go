package matrix

import "github.com/pheno-master/recon3d/src/internal/geometry/vector"

type Matrix4x4 [16]float64

func (m Matrix4x4) Multiply(other Matrix4x4) Matrix4x4 {
	return Matrix4x4{}
}

func (m Matrix4x4) MultiplyVector(vector vector.Vector) vector.Vector {
	return nil
}

func (m Matrix4x4) Transpose() Matrix4x4 {
	return Matrix4x4{}
}

func (m Matrix4x4) Inverse() (Matrix4x4, bool) {
	return Matrix4x4{}, false
}

func (m Matrix4x4) TransformPoint(point vector.Vector) vector.Vector {
	return nil
}

func (m Matrix4x4) Rotation() Matrix4x4 {
	return Matrix4x4{}
}

func (m Matrix4x4) Translation() vector.Vector {
	return nil
}

func (m Matrix4x4) RigigInverse() Matrix4x4 {
	return Matrix4x4{}
}
