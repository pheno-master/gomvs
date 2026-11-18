package vector

import "math"

type Vector3D struct {
	X float64
	Y float64
	Z float64
}

func (v Vector3D) Add(other Vector3D) Vector3D {
	return Vector3D{
		X: v.X + other.X,
		Y: v.Y + other.Y,
		Z: v.Z + other.Z,
	}
}

func (v Vector3D) Subtract(other Vector3D) Vector3D {
	return Vector3D{
		X: v.X - other.X,
		Y: v.Y - other.Y,
		Z: v.Z - other.Z,
	}
}

func (v Vector3D) Scale(scalar float64) Vector3D {
	return Vector3D{
		X: v.X * scalar,
		Y: v.Y * scalar,
		Z: v.Z * scalar,
	}
}

func (v Vector3D) Negative() Vector3D {
	return Vector3D{
		X: -v.X,
		Y: -v.Y,
		Z: -v.Z,
	}
}

func (v Vector3D) Dot(other Vector3D) float64 {
	return v.X*other.X + v.Y*other.Y + v.Z*other.Z
}

func (v Vector3D) Cross(other Vector3D) Vector3D {
	return Vector3D{
		X: v.Y*other.Z - v.Z*other.Y,
		Y: v.Z*other.X - v.X*other.Z,
		Z: v.X*other.Y - v.Y*other.X,
	}
}

func (v Vector3D) Norm() float64 {
	return math.Sqrt(v.Dot(v))
}

func (v Vector3D) Norm2() float64 {
	return v.Dot(v)
}

func (v Vector3D) Distance(other Vector3D) float64 {
	return v.Subtract(other).Norm()
}

func (v Vector3D) Normalize() Vector3D {
	norm := v.Norm()
	if norm == 0 {
		return Vector3D{0, 0, 0}
	}

	return Vector3D{
		X: v.X / norm,
		Y: v.Y / norm,
		Z: v.Z / norm,
	}
}

func (v Vector3D) Minimum(other Vector3D) Vector3D {
	return Vector3D{
		X: math.Min(v.X, other.X),
		Y: math.Min(v.Y, other.Y),
		Z: math.Min(v.Z, other.Z),
	}
}

func (v Vector3D) Maximum(other Vector3D) Vector3D {
	return Vector3D{
		X: math.Max(v.X, other.X),
		Y: math.Max(v.Y, other.Y),
		Z: math.Max(v.Z, other.Z),
	}
}

func (v Vector3D) ApproximatelyEqual(other Vector3D, eps float64) bool {
	x_diff := math.Abs(v.X - other.X)
	y_diff := math.Abs(v.Y - other.Y)
	z_diff := math.Abs(v.Z - other.Z)

	return x_diff <= eps && y_diff <= eps && z_diff <= eps
}

func AngleBetween(a, b Vector3D) float64 {
	c := a.Normalize().Dot(b.Normalize())
	return math.Acos(math.Max(-1, math.Min(1, c)))
}
