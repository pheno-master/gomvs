package hull

import (
	"math"
	"testing"

	"github.com/pheno-master/gomvs/src/camera"
	"github.com/pheno-master/gomvs/src/dataset"
	"github.com/pheno-master/gomvs/src/geometry/aabb"
	"github.com/pheno-master/gomvs/src/geometry/matrix"
	"github.com/pheno-master/gomvs/src/geometry/vector"
	"github.com/pheno-master/gomvs/src/image"
	"github.com/pheno-master/gomvs/src/volume"
)

const sphereRadius = 0.05

func lookAtCamera(k camera.Intrinsics, centre, target vector.Vector3D) camera.Camera {
	forward := target.Subtract(centre).Normalize()
	up := vector.Vector3D{X: 0, Y: 0, Z: 1}
	if math.Abs(forward.Dot(up)) > 0.99 {
		up = vector.Vector3D{X: 0, Y: 1, Z: 0}
	}

	right := forward.Cross(up).Normalize()
	down := forward.Cross(right)
	rotation := matrix.Matrix3x3{
		right.X, down.X, forward.X,
		right.Y, down.Y, forward.Y,
		right.Z, down.Z, forward.Z,
	}

	return camera.NewCamera(k, matrix.FromRotationTranslation(rotation, centre))
}

// sphereFrame is a view of a sphere at the origin with its exact silhouette as mask.
func sphereFrame(k camera.Intrinsics, centre vector.Vector3D) *dataset.Frame {
	c := lookAtCamera(k, centre, vector.Vector3D{})
	mask := image.NewMask(k.Width, k.Height)

	for y := range k.Height {
		for x := range k.Width {
			origin, direction := c.Ray(float64(x), float64(y))
			// distance from the sphere centre to the ray
			closest := origin.Add(direction.Scale(-origin.Dot(direction)))
			if closest.Norm() <= sphereRadius {
				mask.Pixels[y*k.Width+x] = 1
			}
		}
	}

	return &dataset.Frame{Camera: c, Mask: mask}
}

func sphereViews() []*dataset.Frame {
	k := camera.Intrinsics{Fx: 200, Fy: 200, Cx: 63.5, Cy: 63.5, Width: 128, Height: 128}
	var frames []*dataset.Frame

	for i := range 8 {
		a := 2 * math.Pi * float64(i) / 8
		frames = append(frames, sphereFrame(k, vector.Vector3D{X: 0.4 * math.Cos(a), Y: 0.4 * math.Sin(a), Z: 0.1}))
	}

	return append(frames, sphereFrame(k, vector.Vector3D{X: 0, Y: 0.01, Z: 0.4}))
}

func TestCarveSphere(t *testing.T) {
	box := aabb.AABB{Minimum: vector.Vector3D{X: -0.1, Y: -0.1, Z: -0.1}, Maximum: vector.Vector3D{X: 0.1, Y: 0.1, Z: 0.1}}
	h := NewFullHull(volume.SpecificationFromAABB(box, 0.005))
	parameters := Parameters{MinimumViews: 3}

	for _, f := range sphereViews() {
		if err := h.CarveFrame(f, parameters); err != nil {
			t.Fatal(err)
		}
	}

	h.Finalize(parameters)

	sphereVolume := 4.0 / 3 * math.Pi * math.Pow(sphereRadius, 3)
	hullVolume := float64(h.OccupiedCount()) * math.Pow(0.005, 3)

	// A hull from 9 views is larger than the sphere, but not by much.
	if hullVolume < sphereVolume || hullVolume > 1.6*sphereVolume {
		t.Fatalf("hull volume %.2e m³, sphere %.2e m³", hullVolume, sphereVolume)
	}

	for _, p := range h.Points().Points {
		if p.Norm() > 1.5*sphereRadius {
			t.Fatalf("hull voxel at %.3f m from the centre", p.Norm())
		}
	}
}

func TestCarveNeedsMask(t *testing.T) {
	h := NewFullHull(volume.GridSpecification{VoxelSize: 1, NX: 1, NY: 1, NZ: 1})
	if err := h.CarveFrame(&dataset.Frame{}, Parameters{}); err == nil {
		t.Fatal("carving without a mask did not fail")
	}
}

func TestRenderBoundsBracketSphere(t *testing.T) {
	box := aabb.AABB{Minimum: vector.Vector3D{X: -0.1, Y: -0.1, Z: -0.1}, Maximum: vector.Vector3D{X: 0.1, Y: 0.1, Z: 0.1}}
	h := NewFullHull(volume.SpecificationFromAABB(box, 0.005))
	for _, f := range sphereViews() {
		h.CarveFrame(f, Parameters{})
	}

	view := sphereViews()[0]
	bounds := h.RenderBounds(view.Camera, 0)
	centre := (view.Camera.K.Height/2)*view.Camera.K.Width + view.Camera.K.Width/2

	// The camera is 0.412 m from the sphere centre: the surface is at about 0.36 m.
	surface := float32(view.Camera.Center.Norm() - sphereRadius)
	if !bounds.Valid(centre) || bounds.Near[centre] > surface || bounds.Far[centre] < surface {
		t.Fatalf("bounds %.3f..%.3f do not hold the surface at %.3f", bounds.Near[centre], bounds.Far[centre], surface)
	}

	if bounds.Valid(0) {
		t.Fatal("image corner has bounds, but no voxel projects there")
	}
}

func TestBoxBoundsMinimumDepth(t *testing.T) {
	k := camera.Intrinsics{Fx: 100, Fy: 100, Cx: 15.5, Cy: 15.5, Width: 32, Height: 32}
	c := lookAtCamera(k, vector.Vector3D{X: 0, Y: 0, Z: 0.05}, vector.Vector3D{X: 0, Y: 0, Z: -1})
	box := aabb.AABB{Minimum: vector.Vector3D{X: -0.2, Y: -0.2, Z: -0.4}, Maximum: vector.Vector3D{X: 0.2, Y: 0.2, Z: 0.1}}

	bounds := BoxBounds(c, box, 0, 0.15)
	if bounds.Near[0] != 0.15 || math.Abs(float64(bounds.Far[0])-0.45) > 1e-6 {
		t.Fatalf("bounds %.3f..%.3f, want 0.150..0.450", bounds.Near[0], bounds.Far[0])
	}
}
