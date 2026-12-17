package volume

import (
	"testing"

	"github.com/pheno-master/gomvs/src/geometry/aabb"
	"github.com/pheno-master/gomvs/src/geometry/vector"
)

func TestSpecificationCoversBox(t *testing.T) {
	box := aabb.AABB{Minimum: vector.Vector3D{X: -0.1, Y: 0, Z: 1}, Maximum: vector.Vector3D{X: 0.1, Y: 0.05, Z: 1.01}}
	spec := SpecificationFromAABB(box, 0.02)

	if spec.NX != 10 || spec.NY != 3 || spec.NZ != 1 {
		t.Fatalf("grid %dx%dx%d, want 10x3x1", spec.NX, spec.NY, spec.NZ)
	}

	if b := spec.Bounds(); b.Maximum.X < box.Maximum.X || b.Maximum.Y < box.Maximum.Y || b.Maximum.Z < box.Maximum.Z {
		t.Fatalf("grid bounds %v do not cover the box %v", b, box)
	}
}

func TestCenterAndWorldToVoxelRoundTrip(t *testing.T) {
	spec := GridSpecification{Origin: vector.Vector3D{X: 1, Y: 2, Z: 3}, VoxelSize: 0.5, NX: 4, NY: 5, NZ: 6}

	for _, ijk := range [][3]int{{0, 0, 0}, {3, 4, 5}, {2, 1, 4}} {
		i, j, k, ok := spec.WorldToVoxel(spec.Center(ijk[0], ijk[1], ijk[2]))
		if !ok || i != ijk[0] || j != ijk[1] || k != ijk[2] {
			t.Fatalf("voxel %v -> centre -> (%d %d %d %v)", ijk, i, j, k, ok)
		}

		if ci, cj, ck := spec.Coordinates(spec.Index(ijk[0], ijk[1], ijk[2])); ci != ijk[0] || cj != ijk[1] || ck != ijk[2] {
			t.Fatalf("index round trip of %v gave %d %d %d", ijk, ci, cj, ck)
		}
	}

	if _, _, _, ok := spec.WorldToVoxel(vector.Vector3D{X: 0.9, Y: 2, Z: 3}); ok {
		t.Fatal("point outside the grid reported inside")
	}
}
