package dataset

import (
	"encoding/json"
	"fmt"
	"math"
	"os"
	"path/filepath"
	"strings"
	"testing"

	"github.com/pheno-master/recon3d/src/camera"
	"github.com/pheno-master/recon3d/src/geometry/aabb"
	"github.com/pheno-master/recon3d/src/geometry/matrix"
	"github.com/pheno-master/recon3d/src/geometry/vector"
	"github.com/pheno-master/recon3d/src/image"
)

func lookAt(eye, target, up vector.Vector3D) matrix.Matrix4x4 {
	z := target.Subtract(eye).Normalize()
	x := z.Cross(up).Normalize()
	y := z.Cross(x)

	return matrix.FromRotationTranslation(matrix.Matrix3x3{x.X, y.X, z.X, x.Y, y.Y, z.Y, x.Z, y.Z, z.Z}, eye)
}

// writeScan creates a small scan of n cameras on a ring looking at target.
func writeScan(t *testing.T, n int, target vector.Vector3D, mutate func(i int, T []float64)) string {
	t.Helper()
	dir := t.TempDir()
	k := camera.Intrinsics{
		Fx:         80,
		Fy:         80,
		Cx:         31.5,
		Cy:         23.5,
		Width:      64,
		Height:     48,
		Distortion: [5]float64{-0.05, 0, 0, 0, 0},
	}

	writeJSON(t, filepath.Join(dir, "intrinsics.json"), k)
	os.MkdirAll(filepath.Join(dir, "frames"), 0o755)

	var frames []map[string]any
	for i := 0; i < n; i++ {
		a := 2 * math.Pi * float64(i) / float64(n)
		eye := target.Add(vector.Vector3D{X: 0.4 * math.Cos(a), Y: 0.4 * math.Sin(a), Z: 0.25})
		T := lookAt(eye, target, vector.Vector3D{Z: 1})
		s := T[:]

		if mutate != nil {
			mutate(i, s)
		}

		name := fmt.Sprintf("frames/%06d.png", i)

		im := image.NewRGB(k.Width, k.Height)
		for p := range im.Pixels {
			im.Pixels[p] = uint8(p + i)
		}

		if err := im.SavePNG(filepath.Join(dir, name)); err != nil {
			t.Fatal(err)
		}

		frames = append(frames, map[string]any{"id": i, "image": name, "stamp": float64(i), "T_world_cam": s})
	}

	writeJSON(t, filepath.Join(dir, "poses.json"), map[string]any{
		"convention": "T_world_cam, row-major, optical frame, metres",
		"frames":     frames,
	})

	return dir
}

func writeJSON(t *testing.T, path string, v any) {
	t.Helper()

	b, _ := json.MarshalIndent(v, "", "  ")
	if err := os.WriteFile(path, b, 0o644); err != nil {
		t.Fatal(err)
	}
}

func TestLoadAndImages(t *testing.T) {
	target := vector.Vector3D{X: 0.1, Y: -0.05, Z: 0.08}

	ds, err := Load(writeScan(t, 8, target, nil))
	if err != nil {
		t.Fatal(err)
	}

	if len(ds.Frames) != 8 {
		t.Fatalf("got %d frames", len(ds.Frames))
	}

	for _, f := range ds.Frames {
		if a := f.Camera.AngleTo(target); a > 1e-9 {
			t.Fatalf("frame %d not looking at target (%.3g rad)", f.ID, a)
		}
	}

	if err := ds.LoadImages(LoadOptions{Scale: 2, KeepColor: true}); err != nil {
		t.Fatal(err)
	}

	f := ds.Frames[0]
	if f.Gray.Width != 32 || f.Gray.Height != 24 || f.Color == nil {
		t.Fatalf("image size %dx%d", f.Gray.Width, f.Gray.Height)
	}

	if f.Camera.K.HasDistortion() || f.Camera.K.Width != 32 || ds.Intrinsics.Fx != 40 {
		t.Fatalf("camera intrinsics not updated: %+v", f.Camera.K)
	}

	// The target must still project to the image centre after downsampling.
	u, v, _, ok := f.Camera.Project(target)
	if !ok || math.Abs(u-f.Camera.K.Cx) > 1e-9 || math.Abs(v-f.Camera.K.Cy) > 1e-9 {
		t.Fatalf("target at (%.3f, %.3f), want (%.3f, %.3f)", u, v, f.Camera.K.Cx, f.Camera.K.Cy)
	}
}

func TestEstimateLookAtPoint(t *testing.T) {
	target := vector.Vector3D{X: 0.02, Y: 0.03, Z: 0.1}

	ds, err := Load(writeScan(t, 12, target, nil))
	if err != nil {
		t.Fatal(err)
	}

	p, rms, ok := ds.EstimateLookAtPoint()
	if !ok || !p.ApproximatelyEqual(target, 1e-9) || rms > 1e-9 {
		t.Fatalf("look-at point %v (rms %.3g), want %v", p, rms, target)
	}
}

func TestRejectsBadPoses(t *testing.T) {
	cases := map[string]func(i int, T []float64){
		"transposed": func(i int, T []float64) { // row/column-major mix-up
			for r := 0; r < 4; r++ {
				for c := r + 1; c < 4; c++ {
					T[4*r+c], T[4*c+r] = T[4*c+r], T[4*r+c]
				}
			}
		},
		"millimetres": func(i int, T []float64) { T[3] *= 1000; T[7] *= 1000; T[11] *= 1000 },
		"mirrored":    func(i int, T []float64) { T[0], T[4], T[8] = -T[0], -T[4], -T[8] },
	}

	want := map[string]string{"transposed": "last row", "millimetres": "millimetres", "mirrored": "rotation"}

	for name, mut := range cases {
		_, err := Load(writeScan(t, 3, vector.Vector3D{}, mut))
		if err == nil || !strings.Contains(err.Error(), want[name]) {
			t.Fatalf("%s: got error %v", name, err)
		}
	}
}

func TestSubset(t *testing.T) {
	ds, _ := Load(writeScan(t, 5, vector.Vector3D{}, nil))

	sub, err := ds.Subset([]int{4, 0})
	if err != nil || len(sub.Frames) != 2 || sub.Frames[0].ID != 4 {
		t.Fatalf("subset: %v %v", sub, err)
	}

	if _, err := ds.Subset([]int{99}); err == nil {
		t.Fatal("missing id not reported")
	}
}

func TestPlantBoxFromMetadata(t *testing.T) {
	dir := writeScan(t, 4, vector.Vector3D{}, nil)

	ds, err := Load(dir)
	if err != nil {
		t.Fatal(err)
	}

	// no metadata.json: no box, no error
	if _, ok, err := ds.PlantBox(); ok || err != nil {
		t.Fatalf("without metadata: ok=%v err=%v, want false, nil", ok, err)
	}

	cylinder := func(enabled bool, center []float64, r, h float64) map[string]any {
		return map[string]any{"config": map[string]any{"obstacle": map[string]any{
			"enabled": enabled, "center": center, "radius": r, "height": h, "planning_frame": "base_link"}}}
	}

	writeJSON(t, filepath.Join(dir, "metadata.json"), cylinder(true, []float64{0, 0, -0.705}, 0.2, 0.3))

	box, ok, err := ds.PlantBox()
	if !ok || err != nil {
		t.Fatalf("with a cylinder: ok=%v err=%v", ok, err)
	}

	want := aabb.AABB{Minimum: vector.Vector3D{X: -0.2, Y: -0.2, Z: -0.855}, Maximum: vector.Vector3D{X: 0.2, Y: 0.2, Z: -0.555}}
	if box.Minimum.Subtract(want.Minimum).Norm() > 1e-12 || box.Maximum.Subtract(want.Maximum).Norm() > 1e-12 {
		t.Fatalf("box %+v, want %+v", box, want)
	}

	writeJSON(t, filepath.Join(dir, "metadata.json"), cylinder(false, []float64{0, 0, -0.705}, 0.2, 0.3))
	if _, ok, err := ds.PlantBox(); ok || err != nil {
		t.Fatalf("disabled cylinder: ok=%v err=%v, want false, nil", ok, err)
	}

	writeJSON(t, filepath.Join(dir, "metadata.json"), cylinder(true, []float64{0, 0}, 0.2, 0.3))
	if _, _, err := ds.PlantBox(); err == nil {
		t.Fatal("a cylinder with a 2-value centre must be an error")
	}
}
