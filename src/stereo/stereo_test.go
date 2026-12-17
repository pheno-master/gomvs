package stereo

import (
	"math"
	"testing"

	"github.com/pheno-master/gomvs/src/camera"
	"github.com/pheno-master/gomvs/src/dataset"
	"github.com/pheno-master/gomvs/src/geometry/matrix"
	"github.com/pheno-master/gomvs/src/geometry/vector"
	"github.com/pheno-master/gomvs/src/hull"
	"github.com/pheno-master/gomvs/src/image"
)

// texture is a smooth random-looking pattern on the plane (metres).
func texture(x, y float64) float32 {
	v := math.Sin(97*x)*math.Cos(83*y) + 0.5*math.Sin(211*x+157*y) + 0.3*math.Cos(331*x-277*y)
	return float32(0.5 + 0.25*v)
}

// lookAtCamera places a camera at centre looking at target (optical frame: +Z forward, +Y down).
func lookAtCamera(k camera.Intrinsics, centre, target vector.Vector3D) camera.Camera {
	forward := target.Subtract(centre).Normalize()
	right := forward.Cross(vector.Vector3D{X: 0, Y: 1, Z: 0}).Normalize()
	down := forward.Cross(right)
	rotation := matrix.Matrix3x3{
		right.X, down.X, forward.X,
		right.Y, down.Y, forward.Y,
		right.Z, down.Z, forward.Z,
	}

	return camera.NewCamera(k, matrix.FromRotationTranslation(rotation, centre))
}

// renderPlane renders the textured plane z = 0 into a frame.
func renderPlane(c camera.Camera) *dataset.Frame {
	g := image.NewGray(c.K.Width, c.K.Height)
	for y := range c.K.Height {
		for x := range c.K.Width {
			origin, direction := c.Ray(float64(x), float64(y))
			t := -origin.Z / direction.Z
			p := origin.Add(direction.Scale(t))
			g.Pixels[y*c.K.Width+x] = texture(p.X, p.Y)
		}
	}

	return &dataset.Frame{Camera: c, Gray: g}
}

func testIntrinsics() camera.Intrinsics {
	return camera.Intrinsics{Fx: 300, Fy: 300, Cx: 79.5, Cy: 59.5, Width: 160, Height: 120}
}

func TestPlaneSweepRecoversPlaneDepth(t *testing.T) {
	k := testIntrinsics()
	target := vector.Vector3D{}
	reference := renderPlane(lookAtCamera(k, vector.Vector3D{X: 0, Y: 0, Z: 0.4}, target))
	left := renderPlane(lookAtCamera(k, vector.Vector3D{X: -0.06, Y: 0.01, Z: 0.4}, target))
	right := renderPlane(lookAtCamera(k, vector.Vector3D{X: 0.05, Y: -0.03, Z: 0.39}, target))

	bounds := hull.NewDepthBounds(k.Width, k.Height)
	for i := range bounds.Near {
		bounds.Near[i], bounds.Far[i] = 0.3, 0.5
	}

	parameters := Parameters{NumberOfDepths: 128, Window: 3, TopK: 1, MinimumScore: 0.5, Subpixel: true}
	depthMap := PlaneSweep(reference, []*dataset.Frame{left, right}, bounds, parameters)

	var errors []float64
	for y := 10; y < k.Height-10; y++ {
		for x := 10; x < k.Width-10; x++ {
			d := depthMap.Depth[y*k.Width+x]
			if d <= 0 {
				continue
			}

			// The plane z = 0 seen straight down from z = 0.4: every pixel's depth is 0.4.
			errors = append(errors, math.Abs(float64(d)-0.4))
		}
	}

	if len(errors) < (k.Width-20)*(k.Height-20)/2 {
		t.Fatalf("only %d pixels got a depth", len(errors))
	}

	var sum float64
	for _, e := range errors {
		sum += e
	}

	if mean := sum / float64(len(errors)); mean > 0.002 {
		t.Fatalf("mean depth error %.4f m, want < 2 mm", mean)
	}
}

func TestInverseDepthSamples(t *testing.T) {
	d := inverseDepthSamples(0.3, 0.6, 3)
	if math.Abs(d[0]-0.3) > 1e-6 || math.Abs(d[2]-0.6) > 1e-6 || math.Abs(1/d[1]-(1/0.3+1/0.6)/2) > 1e-4 {
		t.Fatalf("samples %v", d)
	}
}

func TestIntegralImageWindowSum(t *testing.T) {
	values := make([]float32, 5*4)
	for i := range values {
		values[i] = float32(i)
	}

	ii := newIntegralImage(5, 4)
	ii.build(values)

	// Window radius 1 around (2, 1): rows 0..2, columns 1..3.
	var want float64
	for y := 0; y <= 2; y++ {
		for x := 1; x <= 3; x++ {
			want += float64(values[y*5+x])
		}
	}

	if got := ii.windowSum(2, 1, 1); got != want {
		t.Fatalf("window sum %v, want %v", got, want)
	}
}

func TestSelectNeighborsByAngle(t *testing.T) {
	k := testIntrinsics()
	target := vector.Vector3D{}
	frames := []*dataset.Frame{
		{Camera: lookAtCamera(k, vector.Vector3D{X: 0, Y: 0, Z: 0.4}, target)},
		{Camera: lookAtCamera(k, vector.Vector3D{X: 0.0001, Y: 0, Z: 0.4}, target)}, // ~0 deg: too close
		{Camera: lookAtCamera(k, vector.Vector3D{X: 0.1, Y: 0, Z: 0.4}, target)},    // ~14 deg
		{Camera: lookAtCamera(k, vector.Vector3D{X: 0.05, Y: 0, Z: 0.4}, target)},   // ~7 deg
		{Camera: lookAtCamera(k, vector.Vector3D{X: 0.4, Y: 0, Z: 0.1}, target)},    // ~76 deg: too far
	}

	got := SelectNeighbors(frames, 0, Parameters{NumberOfNeighbors: 3, MinimumAngleDegrees: 2, MaximumAngleDegrees: 40})
	if len(got) != 2 || got[0] != 3 || got[1] != 2 {
		t.Fatalf("neighbours %v, want [3 2]", got)
	}
}
