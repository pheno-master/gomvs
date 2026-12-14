package matrix

import (
	"math"

	"github.com/pheno-master/recon3d/src/geometry/vector"
)

type Matrix3x3 [9]float64

func Identity3x3() Matrix3x3 {
	return Matrix3x3{
		1, 0, 0,
		0, 1, 0,
		0, 0, 1,
	}
}

func (m Matrix3x3) At(row, col int) float64 {
	return m[3*row+col]
}

func (m Matrix3x3) Multiply(other Matrix3x3) Matrix3x3 {
	var o Matrix3x3
	for r := 0; r < 3; r++ {
		for c := 0; c < 3; c++ {
			o[3*r+c] = m[3*r]*other[c] + m[3*r+1]*other[3+c] + m[3*r+2]*other[6+c]
		}
	}

	return o
}

func (m Matrix3x3) MultiplyVector(v vector.Vector3D) vector.Vector3D {
	return vector.Vector3D{
		X: m[0]*v.X + m[1]*v.Y + m[2]*v.Z,
		Y: m[3]*v.X + m[4]*v.Y + m[5]*v.Z,
		Z: m[6]*v.X + m[7]*v.Y + m[8]*v.Z,
	}
}

func (m Matrix3x3) Transpose() Matrix3x3 {
	return Matrix3x3{
		m[0], m[3], m[6],
		m[1], m[4], m[7],
		m[2], m[5], m[8],
	}
}

func (m Matrix3x3) Determinant() float64 {
	return m[0]*(m[4]*m[8]-m[5]*m[7]) - m[1]*(m[3]*m[8]-m[5]*m[6]) + m[2]*(m[3]*m[7]-m[4]*m[6])
}

func (m Matrix3x3) Inverse() (Matrix3x3, bool) {
	d := m.Determinant()
	if math.Abs(d) < 1e-12 {
		return Matrix3x3{}, false
	}

	inv := 1 / d

	return Matrix3x3{
		(m[4]*m[8] - m[5]*m[7]) * inv,
		(m[2]*m[7] - m[1]*m[8]) * inv,
		(m[1]*m[5] - m[2]*m[4]) * inv,
		(m[5]*m[6] - m[3]*m[8]) * inv,
		(m[0]*m[8] - m[2]*m[6]) * inv,
		(m[2]*m[3] - m[0]*m[5]) * inv,
		(m[3]*m[7] - m[4]*m[6]) * inv,
		(m[1]*m[6] - m[0]*m[7]) * inv,
		(m[0]*m[4] - m[1]*m[3]) * inv,
	}, true
}

func (m Matrix3x3) Column(col int) vector.Vector3D {
	return vector.Vector3D{
		X: m[col],
		Y: m[3+col],
		Z: m[6+col],
	}
}

// IsRotation reports whether m is a proper rotation within eps: orthonormal
// (m·mᵀ = I) and not a mirror (determinant +1, where a mirror has -1).
func (m Matrix3x3) IsRotation(eps float64) bool {
	p := m.Multiply(m.Transpose())
	id := Identity3x3()

	for i := range p {
		if math.Abs(p[i]-id[i]) > eps {
			return false
		}
	}

	return math.Abs(m.Determinant()-1) <= eps
}
