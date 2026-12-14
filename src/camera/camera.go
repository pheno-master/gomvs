package camera

import (
	"github.com/pheno-master/recon3d/src/geometry/matrix"
	"github.com/pheno-master/recon3d/src/geometry/vector"
)

// Camera is a calibrated camera at a known pose.
type Camera struct {
	K          Intrinsics
	CamToWorld matrix.Matrix4x4
	WorldToCam matrix.Matrix4x4 // cached inverse of CamToWorld
	Center     vector.Vector3D  // camera centre in world coordinates
}

// NewCamera builds a camera from intrinsics and its camera-to-world pose.
func NewCamera(k Intrinsics, camToWorld matrix.Matrix4x4) Camera {
	return Camera{
		K:          k,
		CamToWorld: camToWorld,
		WorldToCam: camToWorld.RigidInverse(),
		Center:     camToWorld.Translation(),
	}
}

// WithIntrinsics returns the same pose with new intrinsics (e.g. after
// undistortion or downsampling).
func (c Camera) WithIntrinsics(k Intrinsics) Camera {
	c.K = k
	return c
}

// ProjectCam projects a point in camera coordinates. Distortion is applied
// if the intrinsics have any. ok is false if the point is behind the camera
// or outside the image.
func (c Camera) ProjectCam(pc vector.Vector3D) (u, v float64, ok bool) {
	if pc.Z <= 1e-9 {
		return 0, 0, false
	}

	x, y := pc.X/pc.Z, pc.Y/pc.Z
	if c.K.HasDistortion() {
		x, y = c.K.Distort(x, y)
	}

	u = c.K.Fx*x + c.K.Cx
	v = c.K.Fy*y + c.K.Cy
	ok = u >= -0.5 && v >= -0.5 && u < float64(c.K.Width)-0.5 && v < float64(c.K.Height)-0.5

	return u, v, ok
}

// Project projects a world point to pixel coordinates and returns its depth
// (Z in the camera frame). ok is false if the point is behind the camera or
// outside the image; u, v and depth are still returned for points in front.
func (c Camera) Project(pw vector.Vector3D) (u, v, depth float64, ok bool) {
	pc := c.WorldToCam.TransformPoint(pw)
	u, v, ok = c.ProjectCam(pc)

	return u, v, pc.Z, ok
}

// UnprojectCam returns the camera-frame point at pixel (u, v) with depth Z.
// Distortion is removed if the intrinsics have any.
func (c Camera) UnprojectCam(u, v, depth float64) vector.Vector3D {
	x := (u - c.K.Cx) / c.K.Fx
	y := (v - c.K.Cy) / c.K.Fy
	if c.K.HasDistortion() {
		x, y = c.K.Undistort(x, y)
	}
	return vector.Vector3D{X: x * depth, Y: y * depth, Z: depth}
}

// Unproject returns the world point at pixel (u, v) with depth Z (not the
// distance along the ray).
func (c Camera) Unproject(u, v, depth float64) vector.Vector3D {
	return c.CamToWorld.TransformPoint(c.UnprojectCam(u, v, depth))
}

// Ray returns the camera centre and the unit direction through pixel (u, v)
// in world coordinates.
func (c Camera) Ray(u, v float64) (origin, dir vector.Vector3D) {
	d := c.UnprojectCam(u, v, 1)
	return c.Center, c.CamToWorld.TransformDirection(d).Normalize()
}

// ViewDirection is the optical axis (+Z of the camera) in world coordinates.
func (c Camera) ViewDirection() vector.Vector3D {
	return c.CamToWorld.TransformDirection(vector.Vector3D{X: 0, Y: 0, Z: 1}).Normalize()
}

// AngleTo returns the angle in radians between the optical axis and the
// direction from the camera centre to p. A small value means the camera is
// looking at p. Useful to catch pose-convention errors (camera_link vs the
// optical frame shows up as roughly 90°).
func (c Camera) AngleTo(p vector.Vector3D) float64 {
	return vector.AngleBetween(c.ViewDirection(), p.Subtract(c.Center))
}
