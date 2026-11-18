package dataset

import (
	"errors"
	"fmt"
	"math"
	"path/filepath"

	"github.com/pheno-master/recon3d/src/camera"
	"github.com/pheno-master/recon3d/src/geometry/matrix"
	"github.com/pheno-master/recon3d/src/geometry/vector"
	"github.com/pheno-master/recon3d/src/parallell"
)

// Dataset is a full scan.
type Dataset struct {
	Root       string
	Convention string
	RawIntr    camera.Intrinsics // as calibrated, with distortion
	Intr       camera.Intrinsics // intrinsics of the loaded images (after LoadImages)
	Frames     []*Frame
}

// Load parses intrinsics.json and poses.json and validates every pose. It
// does not read any images; call LoadImages for that.
func Load(root string) (*Dataset, error) {
	root, err := filepath.Abs(root)
	if err != nil {
		return nil, err
	}

	ds := &Dataset{Root: root}

	if err := readJSON(filepath.Join(root, "intrinsics.json"), &ds.RawIntr); err != nil {
		return nil, err
	}

	k := ds.RawIntr
	if k.Fx <= 0 || k.Fy <= 0 || k.Width <= 0 || k.Height <= 0 {
		return nil, fmt.Errorf("intrinsics.json: invalid values %+v", k)
	}

	ds.Intr = k

	frames, conv, err := readPoses(filepath.Join(root, "poses.json"))
	if err != nil {
		return nil, err
	}

	ds.Convention = conv
	if len(frames) == 0 {
		return nil, errors.New("poses.json: no frames")
	}

	seen := map[int]bool{}
	for _, fj := range frames {
		if seen[fj.ID] {
			return nil, fmt.Errorf("poses.json: duplicate frame id %d", fj.ID)
		}

		seen[fj.ID] = true

		T, ok := matrix.Matrix4x4FromSlice(fj.TWorldCam)
		if !ok {
			return nil, fmt.Errorf("frame %d: T_world_cam has %d values, want 16", fj.ID, len(fj.TWorldCam))
		}

		if err := validatePose(T); err != nil {
			return nil, fmt.Errorf("frame %d: %w", fj.ID, err)
		}

		f := &Frame{
			ID:        fj.ID,
			Stamp:     fj.Stamp,
			ImagePath: filepath.Join(root, fj.Image),
			Cam:       camera.NewCamera(k, T),
		}

		if fj.Mask != "" {
			f.MaskPath = filepath.Join(root, fj.Mask)
		}

		ds.Frames = append(ds.Frames, f)
	}

	return ds, nil
}

// validatePose checks that T is a proper rigid transform. Catches transposed
// matrices (row/column-major mix-ups), mirrored frames and unit errors early.
func validatePose(T matrix.Matrix4x4) error {
	if T[12] != 0 || T[13] != 0 || T[14] != 0 || T[15] != 1 {
		return fmt.Errorf("last row is %v, want [0 0 0 1] (matrix transposed?)", T[12:])
	}
	if !T.Rotation().IsRotation(1e-3) {
		return fmt.Errorf("rotation part is not a proper rotation (det=%.4f)", T.Rotation().Determinant())
	}
	if t := T.Translation().Norm(); t > 10 {
		return fmt.Errorf("camera %.1f m from origin: millimetres instead of metres?", t)
	}
	return nil
}

// LoadImages reads every image, removes lens distortion, downsamples, and
// updates each frame's camera to the resulting intrinsics. After this call
// all cameras have zero distortion.
func (d *Dataset) LoadImages(opt LoadOptions) error {
	if opt.Scale == 0 {
		opt.Scale = 1
	}
	if opt.Scale&(opt.Scale-1) != 0 {
		return fmt.Errorf("scale %d is not a power of two", opt.Scale)
	}
	var um *camera.UndistortMap
	if d.RawIntr.HasDistortion() {
		um = camera.BuildUndistortMap(d.RawIntr)
	}
	k := d.RawIntr.Undistorted()
	for s := opt.Scale; s > 1; s /= 2 {
		k = k.Downsampled2()
	}

	errs := make([]error, len(d.Frames))
	// Images are decoded in parallel; each worker handles whole frames.
	parallell.For(len(d.Frames), func(low, high int) {
		for i := low; i < high; i++ {
			errs[i] = d.Frames[i].load(um, k, opt)
		}
	})

	for i, err := range errs {
		if err != nil {
			return fmt.Errorf("frame %d: %w", d.Frames[i].ID, err)
		}
	}

	d.Intr = k
	return nil
}

// Subset returns a dataset sharing the selected frames (by frame ID), in the
// given order. Useful for ablations on the number of views.
func (d *Dataset) Subset(ids []int) (*Dataset, error) {
	byID := make(map[int]*Frame, len(d.Frames))
	for _, f := range d.Frames {
		byID[f.ID] = f
	}
	out := *d
	out.Frames = nil
	for _, id := range ids {
		f, ok := byID[id]
		if !ok {
			return nil, fmt.Errorf("no frame with id %d", id)
		}
		out.Frames = append(out.Frames, f)
	}
	return &out, nil
}

// CameraCentres returns every camera centre, e.g. for plotting the capture
// path or estimating the plant position.
func (d *Dataset) CameraCentres() []vector.Vector3D {
	c := make([]vector.Vector3D, len(d.Frames))
	for i, f := range d.Frames {
		c[i] = f.Cam.Center
	}
	return c
}

// EstimateLookAtPoint returns the point closest (in least squares) to all
// optical axes. For a hemisphere scan this is roughly the plant centre, and
// a large residual hints at a pose-convention problem.
func (d *Dataset) EstimateLookAtPoint() (p vector.Vector3D, rmsDist float64, ok bool) {
	// Minimise Σ |(I - d dᵀ)(p - c)|²  →  [Σ (I - d dᵀ)] p = Σ (I - d dᵀ) c
	var A matrix.Matrix3x3
	var b vector.Vector3D
	for _, f := range d.Frames {
		dir := f.Cam.ViewDirection()
		c := f.Cam.Center
		P := matrix.Matrix3x3{
			1 - dir.X*dir.X, -dir.X * dir.Y, -dir.X * dir.Z,
			-dir.Y * dir.X, 1 - dir.Y*dir.Y, -dir.Y * dir.Z,
			-dir.Z * dir.X, -dir.Z * dir.Y, 1 - dir.Z*dir.Z,
		}

		for i := range A {
			A[i] += P[i]
		}

		b = b.Add(P.MultiplyVector(c))
	}

	inv, ok := A.Inverse()
	if !ok {
		return vector.Vector3D{}, 0, false // all axes parallel
	}

	p = inv.MultiplyVector(b)
	var sum float64

	for _, f := range d.Frames {
		dir := f.Cam.ViewDirection()
		v := p.Subtract(f.Cam.Center)
		perp := v.Subtract(dir.Scale(v.Dot(dir)))
		sum += perp.Norm2()
	}

	return p, math.Sqrt(sum / float64(len(d.Frames))), true
}
