package matrix

import (
	"math"
	"testing"

	"github.com/pheno-master/recon3d/src/geometry/vector"
)

func rotateX(angle float64) Matrix3x3 {
	c := math.Cos(angle)
	s := math.Sin(angle)

	return Matrix3x3{
		1, 0, 0,
		0, c, -s,
		0, s, c,
	}
}

func rotateZ(angle float64) Matrix3x3 {
	c := math.Cos(angle)
	s := math.Sin(angle)

	return Matrix3x3{
		c, -s, 0,
		s, c, 0,
		0, 0, 1,
	}
}

func TestCross(t *testing.T) {
	x, y := vector.Vector3D{X: 1, Y: 0, Z: 0}, vector.Vector3D{X: 0, Y: 1, Z: 0}

	if got := x.Cross(y); !got.ApproximatelyEqual(vector.Vector3D{X: 0, Y: 0, Z: 1}, 1e-12) {
		t.Fatalf("x × y = %v, want z", got)
	}
}

func TestMatrix3x3Inverse(t *testing.T) {
	m := Matrix3x3{2, 1, 0, 0, 3, 1, 1, 0, 4}
	inv, ok := m.Inverse()
	if !ok {
		t.Fatal("matrix reported singular")
	}
	p := m.Multiply(inv)
	id := Identity3x3()
	for i := range p {
		if math.Abs(p[i]-id[i]) > 1e-12 {
			t.Fatalf("m * inv(m) = %v, want identity", p)
		}
	}
	if _, ok := (Matrix3x3{1, 2, 3, 2, 4, 6, 0, 0, 1}).Inverse(); ok {
		t.Fatal("singular matrix not detected")
	}
}

func TestIsRotation(t *testing.T) {
	r := rotateZ(0.3).Multiply(rotateX(1.1))
	if !r.IsRotation(1e-9) {
		t.Fatal("valid rotation rejected")
	}
	mirror := r
	mirror[0], mirror[3], mirror[6] = -mirror[0], -mirror[3], -mirror[6]
	if mirror.IsRotation(1e-9) {
		t.Fatal("mirrored matrix (det -1) accepted")
	}
}

func TestRigidInverse(t *testing.T) {
	T := FromRotationTranslation(rotateZ(0.7).Multiply(rotateX(-0.4)), vector.Vector3D{X: 0.1, Y: -0.25, Z: 0.6})
	if got := T.Multiply(T.RigidInverse()); !got.ApproximatelyEqual(Identity4x4(), 1e-12) {
		t.Fatalf("T * T⁻¹ = %v", got)
	}
	p := vector.Vector3D{X: 0.3, Y: 0.2, Z: -0.1}
	if back := T.RigidInverse().TransformPoint(T.TransformPoint(p)); !back.ApproximatelyEqual(p, 1e-12) {
		t.Fatalf("round trip gave %v, want %v", back, p)
	}
}

func TestMatrix4x4MultiplyMatchesTransform(t *testing.T) {
	A := FromRotationTranslation(rotateZ(0.2), vector.Vector3D{X: 1, Y: 0, Z: 0})
	B := FromRotationTranslation(rotateX(0.5), vector.Vector3D{X: 0, Y: 2, Z: 0})
	p := vector.Vector3D{X: 0.5, Y: -0.5, Z: 1}
	want := A.TransformPoint(B.TransformPoint(p))
	if got := A.Multiply(B).TransformPoint(p); !got.ApproximatelyEqual(want, 1e-12) {
		t.Fatalf("(A*B)p = %v, want A(Bp) = %v", got, want)
	}
}
