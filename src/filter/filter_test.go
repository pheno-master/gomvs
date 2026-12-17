package filter

import (
	"testing"

	"github.com/pheno-master/gomvs/src/camera"
	"github.com/pheno-master/gomvs/src/dataset"
	"github.com/pheno-master/gomvs/src/geometry/matrix"
	"github.com/pheno-master/gomvs/src/geometry/vector"
	"github.com/pheno-master/gomvs/src/hull"
	"github.com/pheno-master/gomvs/src/image"
	"github.com/pheno-master/gomvs/src/stereo"
)

// Two cameras looking down -Z at the plane z = 0, side by side.
func planeViews() ([]*dataset.Frame, []*stereo.DepthMap) {
	k := camera.Intrinsics{Fx: 100, Fy: 100, Cx: 31.5, Cy: 31.5, Width: 64, Height: 64}
	down := matrix.Matrix3x3{1, 0, 0, 0, -1, 0, 0, 0, -1} // optical +Z along world -Z
	var frames []*dataset.Frame
	var maps []*stereo.DepthMap

	for _, x := range []float64{0, 0.02} {
		c := camera.NewCamera(k, matrix.FromRotationTranslation(down, vector.Vector3D{X: x, Y: 0, Z: 0.5}))
		frames = append(frames, &dataset.Frame{Camera: c})

		m := stereo.NewDepthMap(k.Width, k.Height)
		for i := range m.Depth {
			m.Depth[i], m.Score[i] = 0.5, 1
		}

		maps = append(maps, m)
	}

	return frames, maps
}

func TestGeometricConsistencyKeepsAgreeingDepths(t *testing.T) {
	frames, maps := planeViews()
	maps[0].Depth[32*64+32] = 0.4 // wrong depth in the reference

	parameters := Parameters{MaximumRelativeDepthError: 0.01, MaximumReprojectionPixels: 1, MinimumAgreeingViews: 1}
	out := GeometricConsistency(maps, frames, [][]int{{1}, {0}}, parameters)

	if out[0].Depth[32*64+32] != 0 {
		t.Fatal("inconsistent depth was kept")
	}

	if out[0].Depth[32*64+20] != 0.5 {
		t.Fatal("consistent depth was removed")
	}

	if maps[0].Depth[32*64+20] != 0.5 {
		t.Fatal("input map was changed")
	}
}

func TestApplyMaskAndBounds(t *testing.T) {
	m := stereo.NewDepthMap(3, 1)
	copy(m.Depth, []float32{0.3, 0.4, 0.5})

	mask := image.NewMask(3, 1)
	mask.Pixels[0], mask.Pixels[1] = 1, 1
	ApplyMask(m, mask)

	bounds := hull.NewDepthBounds(3, 1)
	copy(bounds.Near, []float32{0.35, 0.35, 0.35})
	copy(bounds.Far, []float32{0.45, 0.45, 0.45})
	ApplyDepthBounds(m, bounds)

	if m.Depth[0] != 0 || m.Depth[1] != 0.4 || m.Depth[2] != 0 {
		t.Fatalf("depths %v, want [0 0.4 0]", m.Depth)
	}
}
