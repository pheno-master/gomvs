package vector

type Vector interface {
	Add(other Vector) Vector
	Subtract(other Vector) Vector
	Scale(scalar float64) Vector
	Dot(other Vector) float64
	Cross(other Vector) Vector
	Norm() float64
	Normalize() Vector
}
