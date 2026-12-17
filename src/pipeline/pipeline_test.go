package pipeline

import (
	"encoding/json"
	"fmt"
	"math"
	"os"
	"path/filepath"
	"testing"

	"github.com/pheno-master/gomvs/src/camera"
	"github.com/pheno-master/gomvs/src/dataset"
	"github.com/pheno-master/gomvs/src/geometry/aabb"
	"github.com/pheno-master/gomvs/src/geometry/matrix"
	"github.com/pheno-master/gomvs/src/geometry/vector"
	"github.com/pheno-master/gomvs/src/image"
)

func texture(x, y float64) uint8 {
	v := math.Sin(97*x)*math.Cos(83*y) + 0.5*math.Sin(211*x+157*y) + 0.3*math.Cos(331*x-277*y)
	return uint8(128 + 60*v)
}

// writePlaneScan writes a scan of the textured plane z = 0 seen from three
// cameras 0.4 m above it, in the capture's file layout.
func writePlaneScan(t *testing.T) string {
	root := t.TempDir()
	k := camera.Intrinsics{Fx: 300, Fy: 300, Cx: 79.5, Cy: 59.5, Width: 160, Height: 120}
	if err := os.MkdirAll(filepath.Join(root, "frames"), 0o755); err != nil {
		t.Fatal(err)
	}

	down := matrix.Matrix3x3{1, 0, 0, 0, -1, 0, 0, 0, -1}
	type frameJSON struct {
		ID        int       `json:"id"`
		Image     string    `json:"image"`
		TWorldCam []float64 `json:"T_world_cam"`
	}

	var frames []frameJSON
	for i, centre := range []vector.Vector3D{{X: 0, Y: 0, Z: 0.4}, {X: 0.05, Y: 0, Z: 0.4}, {X: 0, Y: 0.05, Z: 0.4}, {X: -0.04, Y: -0.03, Z: 0.4}} {
		c := camera.NewCamera(k, matrix.FromRotationTranslation(down, centre))
		rgb := image.NewRGB(k.Width, k.Height)

		for y := range k.Height {
			for x := range k.Width {
				origin, direction := c.Ray(float64(x), float64(y))
				p := origin.Add(direction.Scale(-origin.Z / direction.Z))
				v := texture(p.X, p.Y)
				rgb.Set(x, y, v/2, v, v/3)
			}
		}

		name := fmt.Sprintf("frames/%06d.png", i)
		if err := rgb.SavePNG(filepath.Join(root, name)); err != nil {
			t.Fatal(err)
		}

		frames = append(frames, frameJSON{ID: i, Image: name, TWorldCam: c.CamToWorld[:]})
	}

	writeJSON(t, filepath.Join(root, "intrinsics.json"), k)
	writeJSON(t, filepath.Join(root, "poses.json"), map[string]any{"frames": frames})

	return root
}

func writeJSON(t *testing.T, path string, v any) {
	b, err := json.Marshal(v)
	if err != nil {
		t.Fatal(err)
	}

	if err := os.WriteFile(path, b, 0o644); err != nil {
		t.Fatal(err)
	}
}

func TestRunReconstructsPlane(t *testing.T) {
	ds, err := dataset.Load(writePlaneScan(t))
	if err != nil {
		t.Fatal(err)
	}

	config := DefaultConfig()
	config.ImageScale = 1
	config.Segment.Method = ""
	config.MinimumDepth = 0.2
	config.Stereo.NumberOfDepths = 64
	config.Stereo.MinimumAngleDegrees = 0 // cameras look straight down: their axes are parallel
	config.Stereo.Window = 3
	config.Filter.MinimumAgreeingViews = 1
	config.BBox = aabb.AABB{Minimum: vector.Vector3D{X: -0.1, Y: -0.1, Z: -0.05}, Maximum: vector.Vector3D{X: 0.1, Y: 0.1, Z: 0.05}}

	state, timings, err := Run(config, ds)
	if err != nil {
		t.Fatal(err)
	}

	if state.Cloud.Len() < 500 {
		t.Fatalf("only %d points", state.Cloud.Len())
	}

	var sum float64
	for _, p := range state.Cloud.Points {
		sum += math.Abs(p.Z)
	}

	if mean := sum / float64(state.Cloud.Len()); mean > 0.002 {
		t.Fatalf("points are %.4f m from the plane on average, want < 2 mm", mean)
	}

	for _, stage := range []string{"images", "stereo", "consistency", "fusion", "cloud"} {
		if _, ok := timings[stage]; !ok {
			t.Fatalf("no timing for %s: %v", stage, timings)
		}
	}
}

func TestRunNeedsABox(t *testing.T) {
	ds, err := dataset.Load(writePlaneScan(t))
	if err != nil {
		t.Fatal(err)
	}

	config := DefaultConfig()
	config.Segment.Method = ""
	if _, _, err := Run(config, ds); err == nil {
		t.Fatal("ran without a box (no -bbox, no metadata.json)")
	}
}
