package fusion

import (
	"math"
	"testing"

	"github.com/pheno-master/gomvs/src/camera"
	"github.com/pheno-master/gomvs/src/dataset"
	"github.com/pheno-master/gomvs/src/geometry/aabb"
	"github.com/pheno-master/gomvs/src/geometry/matrix"
	"github.com/pheno-master/gomvs/src/geometry/vector"
	"github.com/pheno-master/gomvs/src/stereo"
	"github.com/pheno-master/gomvs/src/volume"
)

// A camera at z = 0.5 looking down at the plane z = 0, with a full depth map.
func planeView() (*dataset.Frame, *stereo.DepthMap) {
	k := camera.Intrinsics{Fx: 100, Fy: 100, Cx: 15.5, Cy: 15.5, Width: 32, Height: 32}
	down := matrix.Matrix3x3{1, 0, 0, 0, -1, 0, 0, 0, -1}
	c := camera.NewCamera(k, matrix.FromRotationTranslation(down, vector.Vector3D{X: 0, Y: 0, Z: 0.5}))

	m := stereo.NewDepthMap(k.Width, k.Height)
	for i := range m.Depth {
		m.Depth[i] = 0.5
	}

	return &dataset.Frame{Camera: c}, m
}

func TestFusePointsOnPlaneWithUpwardNormals(t *testing.T) {
	frame, m := planeView()
	pc := FusePoints([]*stereo.DepthMap{m}, []*dataset.Frame{frame})

	if pc.Len() != 32*32 {
		t.Fatalf("%d points, want %d", pc.Len(), 32*32)
	}

	for i, p := range pc.Points {
		if math.Abs(p.Z) > 1e-9 || pc.Normals[i].Z < 0.999 {
			t.Fatalf("point %v normal %v, want on z = 0 facing up", p, pc.Normals[i])
		}
	}
}

func TestTSDFExtractsPlane(t *testing.T) {
	frame, m := planeView()
	box := aabb.AABB{Minimum: vector.Vector3D{X: -0.05, Y: -0.05, Z: -0.03}, Maximum: vector.Vector3D{X: 0.05, Y: 0.05, Z: 0.03}}
	tsdf := NewTSDF(volume.SpecificationFromAABB(box, 0.005), 0.015)
	tsdf.Integrate(m, frame)

	pc := tsdf.ExtractPoints(1)
	if pc.Len() == 0 {
		t.Fatal("no surface points")
	}

	for _, p := range pc.Points {
		if math.Abs(p.Z) > 0.0025 {
			t.Fatalf("surface point at z = %.4f, want about 0", p.Z)
		}
	}
}
