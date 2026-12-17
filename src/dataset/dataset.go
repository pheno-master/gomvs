package dataset

import (
	"errors"
	"fmt"
	"math"
	"os"
	"path/filepath"

	"github.com/pheno-master/gomvs/src/camera"
	"github.com/pheno-master/gomvs/src/geometry/aabb"
	"github.com/pheno-master/gomvs/src/geometry/matrix"
	"github.com/pheno-master/gomvs/src/geometry/vector"
	"github.com/pheno-master/gomvs/src/parallel"
)

// Dataset is a full scan.
type Dataset struct {
	Root          string
	Convention    string
	RawIntrinsics camera.Intrinsics // as calibrated, with distortion
	Intrinsics    camera.Intrinsics // intrinsics of the loaded images (after LoadImages)
	Frames        []*Frame
}

// SourceFiles names the intrinsics and poses files inside a scan folder, e.g.
// the calibrated intrinsics and the refined poses instead of the captured ones.
type SourceFiles struct {
	IntrinsicsFile string
	PosesFile      string
}

// DefaultSourceFiles are the files the capture writes.
func DefaultSourceFiles() SourceFiles {
	return SourceFiles{IntrinsicsFile: "intrinsics.json", PosesFile: "poses.json"}
}

// Load parses intrinsics.json and poses.json and validates every pose. It
// does not read any images; call LoadImages for that.
func Load(root string) (*Dataset, error) {
	return LoadFrom(root, DefaultSourceFiles())
}

// LoadFrom is Load with other intrinsics and poses files.
func LoadFrom(root string, files SourceFiles) (*Dataset, error) {
	root, err := filepath.Abs(root)
	if err != nil {
		return nil, err
	}

	ds := &Dataset{Root: root}

	if err := readJSON(filepath.Join(root, files.IntrinsicsFile), &ds.RawIntrinsics); err != nil {
		return nil, err
	}

	k := ds.RawIntrinsics
	if k.Fx <= 0 || k.Fy <= 0 || k.Width <= 0 || k.Height <= 0 {
		return nil, fmt.Errorf("%s: invalid values %+v", files.IntrinsicsFile, k)
	}

	ds.Intrinsics = k

	frames, conv, err := readPoses(filepath.Join(root, files.PosesFile))
	if err != nil {
		return nil, err
	}

	ds.Convention = conv
	if len(frames) == 0 {
		return nil, fmt.Errorf("%s: no frames", files.PosesFile)
	}

	seen := map[int]bool{}
	for _, fj := range frames {
		if seen[fj.ID] {
			return nil, fmt.Errorf("%s: duplicate frame id %d", files.PosesFile, fj.ID)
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
			Camera:    camera.NewCamera(k, T),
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
	if d.RawIntrinsics.HasDistortion() {
		um = camera.BuildUndistortMap(d.RawIntrinsics)
	}

	k := d.RawIntrinsics.Undistorted()
	for s := opt.Scale; s > 1; s /= 2 {
		k = k.Downsampled2()
	}

	errs := make([]error, len(d.Frames))
	// Images are decoded in parallel; each worker handles whole frames.
	parallel.For(len(d.Frames), func(low, high int) {
		for i := low; i < high; i++ {
			errs[i] = d.Frames[i].load(um, k, opt)
		}
	})

	for i, err := range errs {
		if err != nil {
			return fmt.Errorf("frame %d: %w", d.Frames[i].ID, err)
		}
	}

	d.Intrinsics = k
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
		c[i] = f.Camera.Center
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
		dir := f.Camera.ViewDirection()
		c := f.Camera.Center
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
		dir := f.Camera.ViewDirection()
		v := p.Subtract(f.Camera.Center)
		perp := v.Subtract(dir.Scale(v.Dot(dir)))
		sum += perp.Norm2()
	}

	return p, math.Sqrt(sum / float64(len(d.Frames))), true
}

// PlantBox is the box around the plant cylinder that the scan was taken with
// (metadata.json, config.obstacle), in the world frame of the poses. ok is
// false if the scan has no metadata.json or its cylinder is disabled; err is
// set if the metadata is there but cannot be read.
func (d *Dataset) PlantBox() (box aabb.AABB, ok bool, err error) {
	path := filepath.Join(d.Root, "metadata.json")
	if _, statErr := os.Stat(path); errors.Is(statErr, os.ErrNotExist) {
		return aabb.AABB{}, false, nil
	}

	var meta struct {
		Config struct {
			Obstacle *obstacleJSON `json:"obstacle"`
		} `json:"config"`
	}

	if err := readJSON(path, &meta); err != nil {
		return aabb.AABB{}, false, err
	}

	o := meta.Config.Obstacle
	if o == nil || !o.Enabled {
		return aabb.AABB{}, false, nil
	}

	if len(o.Center) != 3 || o.Radius <= 0 || o.Height <= 0 {
		return aabb.AABB{}, false, fmt.Errorf("metadata.json: invalid plant cylinder %+v", *o)
	}

	c := vector.Vector3D{X: o.Center[0], Y: o.Center[1], Z: o.Center[2]}
	h := vector.Vector3D{X: o.Radius, Y: o.Radius, Z: o.Height / 2}

	return aabb.AABB{Minimum: c.Subtract(h), Maximum: c.Add(h)}, true, nil
}
