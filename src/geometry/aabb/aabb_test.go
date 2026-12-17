package aabb

import (
	"testing"

	"github.com/pheno-master/gomvs/src/geometry/vector"
)

func TestAABB(t *testing.T) {
	b := EmptyAABB().Extend(vector.Vector3D{X: -1, Y: 0, Z: 2}).Extend(vector.Vector3D{X: 1, Y: 3, Z: -2})

	if !b.Contains(vector.Vector3D{X: 0, Y: 1, Z: 0}) || b.Contains(vector.Vector3D{X: 0, Y: 4, Z: 0}) {
		t.Fatal("Contains wrong")
	}

	if c := b.Center(); !c.ApproximatelyEqual(vector.Vector3D{X: 0, Y: 1.5, Z: 0}, 1e-12) {
		t.Fatalf("center = %v", c)
	}

	for _, e := range b.Edges() {
		d := b.Corners()[e[0]].Subtract(b.Corners()[e[1]])
		nonzero := 0

		for _, v := range []float64{d.X, d.Y, d.Z} {
			if v != 0 {
				nonzero++
			}
		}

		if nonzero != 1 {
			t.Fatalf("edge %v is not axis-aligned", e)
		}
	}
}

func TestParse(t *testing.T) {
	b, err := Parse("-0.22, -0.22, -0.742, 0.22, 0.22, -0.43")
	if err != nil || b.Minimum.Z != -0.742 || b.Maximum.X != 0.22 {
		t.Fatalf("parsed %v, %v", b, err)
	}

	for _, bad := range []string{"1,2,3", "0,0,0,1,1,x", "1,0,0,0,1,1"} {
		if _, err := Parse(bad); err == nil {
			t.Fatalf("%q parsed without error", bad)
		}
	}
}
