package camera

import (
	"math"
	"testing"

	"github.com/pheno-master/recon3d/src/geometry/matrix"
	"github.com/pheno-master/recon3d/src/geometry/vector"
)

func testIntrinsics() Intrinsics {
	return Intrinsics{Fx: 900, Fy: 905, Cx: 639.5, Cy: 359.5, Width: 1280, Height: 720}
}

// lookAt builds a camera-to-world pose in the optical convention, matching
// what the Python side should produce.
func lookAt(eye, target, up vector.Vector3D) matrix.Matrix4x4 {
	z := target.Subtract(eye).Normalize() // forward
	x := z.Cross(up).Normalize()          // right  (up × forward would be left)
	y := z.Cross(x)                       // down
	r := matrix.Matrix3x3{x.X, y.X, z.X, x.Y, y.Y, z.Y, x.Z, y.Z, z.Z}

	return matrix.FromRotationTranslation(r, eye)
}

func TestProjectUnprojectRoundTrip(t *testing.T) {
	cam := NewCamera(testIntrinsics(), lookAt(vector.Vector3D{X: 0.4, Y: 0.1, Z: 0.3}, vector.Vector3D{X: 0, Y: 0, Z: 0}, vector.Vector3D{X: 0, Y: 0, Z: 1}))
	for _, p := range []vector.Vector3D{vector.Vector3D{X: 0, Y: 0, Z: 0}, vector.Vector3D{X: 0.05, Y: -0.02, Z: 0.1}, vector.Vector3D{X: -0.03, Y: 0.04, Z: -0.02}} {
		u, v, d, ok := cam.Project(p)
		if !ok {
			t.Fatalf("point %v not visible", p)
		}
		if back := cam.Unproject(u, v, d); !back.ApproximatelyEqual(p, 1e-9) {
			t.Fatalf("round trip %v -> (%.2f, %.2f, %.3f) -> %v", p, u, v, d, back)
		}
	}
}

func TestLookAtTargetProjectsToCentre(t *testing.T) {
	k := testIntrinsics()
	cam := NewCamera(k, lookAt(vector.Vector3D{X: 0, Y: -0.5, Z: 0.2}, vector.Vector3D{X: 0, Y: 0, Z: 0}, vector.Vector3D{X: 0, Y: 0, Z: 1}))
	u, v, _, ok := cam.Project(vector.Vector3D{X: 0, Y: 0, Z: 0})
	if !ok || math.Abs(u-k.Cx) > 1e-9 || math.Abs(v-k.Cy) > 1e-9 {
		t.Fatalf("target projected to (%.3f, %.3f), want principal point", u, v)
	}
	if a := cam.AngleTo(vector.Vector3D{X: 0, Y: 0, Z: 0}); a > 1e-9 {
		t.Fatalf("AngleTo target = %v rad, want 0", a)
	}
	// A point above the target (world +Z, the 'up' vector) must appear
	// higher in the image, i.e. at smaller v.
	_, vUp, _, _ := cam.Project(vector.Vector3D{X: 0, Y: 0, Z: 0.05})
	if vUp >= v {
		t.Fatalf("point above target at v=%.1f, not above centre v=%.1f: y axis flipped?", vUp, v)
	}
}

func TestBehindCamera(t *testing.T) {
	// The camera at z = 0.5 looks down -z at the origin: z = -1 is in front of it, z = +1 behind it.
	cam := NewCamera(testIntrinsics(), lookAt(vector.Vector3D{X: 0, Y: 0, Z: 0.5}, vector.Vector3D{X: 0, Y: 0, Z: 0}, vector.Vector3D{X: 0, Y: 1, Z: 0}))
	if _, _, _, ok := cam.Project(vector.Vector3D{X: 0, Y: 0, Z: 1}); ok {
		t.Fatal("point behind camera reported visible")
	}
	if _, _, _, ok := cam.Project(vector.Vector3D{X: 0, Y: 0, Z: -1}); !ok {
		t.Fatal("point in front of the camera reported invisible")
	}
}

func TestDistortUndistort(t *testing.T) {
	k := testIntrinsics()
	k.Distortion = [5]float64{-0.12, 0.05, 0.001, -0.0008, -0.01}
	for _, xy := range [][2]float64{{0, 0}, {0.3, -0.2}, {-0.6, 0.35}} {
		xd, yd := k.Distort(xy[0], xy[1])
		x, y := k.Undistort(xd, yd)
		if math.Abs(x-xy[0]) > 1e-9 || math.Abs(y-xy[1]) > 1e-9 {
			t.Fatalf("undistort(distort(%v)) = (%v, %v)", xy, x, y)
		}
	}
	cam := NewCamera(k, lookAt(vector.Vector3D{X: 0.3, Y: 0.3, Z: 0.3}, vector.Vector3D{X: 0, Y: 0, Z: 0}, vector.Vector3D{X: 0, Y: 0, Z: 1}))
	p := vector.Vector3D{X: 0.08, Y: -0.05, Z: 0.04}
	u, v, d, ok := cam.Project(p)
	if !ok {
		t.Fatal("point not visible")
	}
	if back := cam.Unproject(u, v, d); !back.ApproximatelyEqual(p, 1e-8) {
		t.Fatalf("distorted round trip gave %v, want %v", back, p)
	}
}

func TestUndistortMapConsistent(t *testing.T) {
	k := Intrinsics{
		Fx:         200,
		Fy:         200,
		Cx:         79.5,
		Cy:         59.5,
		Width:      160,
		Height:     120,
		Distortion: [5]float64{-0.2, 0.05, 0, 0, 0},
	}
	m := BuildUndistortMap(k)
	// Pixel (u, v) of the undistorted image must sample the distorted image
	// where the distorted camera projects the same 3D ray.
	distorted := NewCamera(k, lookAt(vector.Vector3D{X: 0, Y: 0, Z: 0}, vector.Vector3D{X: 0, Y: 0, Z: 0}, vector.Vector3D{X: 0, Y: 1, Z: 0}))
	ideal := NewCamera(m.Output, lookAt(vector.Vector3D{X: 0, Y: 0, Z: 0}, vector.Vector3D{X: 0, Y: 0, Z: 0}, vector.Vector3D{X: 0, Y: 1, Z: 0}))
	for _, uv := range [][2]int{{0, 0}, {40, 100}, {159, 119}} {
		p := ideal.UnprojectCam(float64(uv[0]), float64(uv[1]), 1)
		su, sv, _ := distorted.ProjectCam(p)
		i := uv[1]*k.Width + uv[0]
		if math.Abs(float64(m.SourceX[i])-su) > 1e-3 || math.Abs(float64(m.SourceY[i])-sv) > 1e-3 {
			t.Fatalf("map at %v = (%v, %v), want (%v, %v)", uv, m.SourceX[i], m.SourceY[i], su, sv)
		}
	}
}

func TestDownsampled2(t *testing.T) {
	k := Intrinsics{Fx: 100, Fy: 100, Cx: 1.5, Cy: 1.5, Width: 4, Height: 4}
	d := k.Downsampled2()
	// The centre of a 4x4 image (1.5) is the centre of the 2x2 image (0.5).
	if d.Cx != 0.5 || d.Cy != 0.5 || d.Width != 2 || d.Fx != 50 {
		t.Fatalf("got %+v", d)
	}
}
