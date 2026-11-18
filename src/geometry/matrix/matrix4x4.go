package matrix

import (
	"math"

	"github.com/pheno-master/recon3d/src/geometry/vector"
)

type Matrix4x4 [16]float64

func Identity4x4() Matrix4x4 {
	return Matrix4x4{
		1, 0, 0, 0,
		0, 1, 0, 0,
		0, 0, 1, 0,
		0, 0, 0, 1,
	}
}

func FromRotationTranslation(rotation Matrix3x3, translation vector.Vector3D) Matrix4x4 {
	return Matrix4x4{
		rotation[0], rotation[1], rotation[2], translation.X,
		rotation[3], rotation[4], rotation[5], translation.Y,
		rotation[6], rotation[7], rotation[8], translation.Z,
		0, 0, 0, 1,
	}
}

func Matrix4x4FromSlice(slice []float64) (Matrix4x4, bool) {
	if len(slice) != 16 {
		return Matrix4x4{}, false
	}

	var m Matrix4x4
	copy(m[:], slice)

	return m, true
}

func (m Matrix4x4) At(row, col int) float64 {
	return m[4*row+col]
}

func (m Matrix4x4) Multiply(other Matrix4x4) Matrix4x4 {
	var o Matrix4x4

	for r := 0; r < 4; r++ {
		for c := 0; c < 4; c++ {
			o[4*r+c] = m[4*r]*other[c] + m[4*r+1]*other[4+c] + m[4*r+2]*other[8+c] + m[4*r+3]*other[12+c]
		}
	}

	return o
}

func (m Matrix4x4) TransformPoint(point vector.Vector3D) vector.Vector3D {
	return vector.Vector3D{
		X: m[0]*point.X + m[1]*point.Y + m[2]*point.Z + m[3],
		Y: m[4]*point.X + m[5]*point.Y + m[6]*point.Z + m[7],
		Z: m[8]*point.X + m[9]*point.Y + m[10]*point.Z + m[11],
	}
}

func (m Matrix4x4) TransformDirection(direction vector.Vector3D) vector.Vector3D {
	return vector.Vector3D{
		X: m[0]*direction.X + m[1]*direction.Y + m[2]*direction.Z,
		Y: m[4]*direction.X + m[5]*direction.Y + m[6]*direction.Z,
		Z: m[8]*direction.X + m[9]*direction.Y + m[10]*direction.Z,
	}
}

func (m Matrix4x4) Rotation() Matrix3x3 {
	return Matrix3x3{
		m[0], m[1], m[2],
		m[4], m[5], m[6],
		m[8], m[9], m[10],
	}
}

func (m Matrix4x4) Translation() vector.Vector3D {
	return vector.Vector3D{
		X: m[3],
		Y: m[7],
		Z: m[11],
	}
}

func (m Matrix4x4) RigidInverse() Matrix4x4 {
	rt := m.Rotation().Transpose()
	t := rt.MultiplyVector(m.Translation().Negative())

	return FromRotationTranslation(rt, t)
}

func (m Matrix4x4) ApproximatelyEqual(other Matrix4x4, eps float64) bool {
	for i := range m {
		if math.Abs(m[i]-other[i]) > eps {
			return false
		}
	}

	return true
}
