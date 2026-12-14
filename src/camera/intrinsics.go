package camera

import "math"

// Intrinsics are the camera's internal parameters. Dist follows OpenCV's
// order: k1, k2, p1, p2, k3.
type Intrinsics struct {
	Fx         float64    `json:"fx"`
	Fy         float64    `json:"fy"`
	Cx         float64    `json:"cx"`
	Cy         float64    `json:"cy"`
	Width      int        `json:"width"`
	Height     int        `json:"height"`
	Distortion [5]float64 `json:"distortion"`
}

// HasDistortion reports whether any distortion coefficient is non-zero.
func (k Intrinsics) HasDistortion() bool {
	for _, d := range k.Distortion {
		if d != 0 {
			return true
		}
	}

	return false
}

// Undistorted returns a copy with all distortion coefficients set to zero.
func (k Intrinsics) Undistorted() Intrinsics {
	k.Distortion = [5]float64{}
	return k
}

// Downsampled2 returns the intrinsics for an image downsampled by 2 with 2x2
// block averaging (see image.Gray.Downsample2). With pixel centres at integer
// coordinates, a new pixel i covers old pixels 2i and 2i+1, so
// c' = (c + 0.5)/2 − 0.5.
func (k Intrinsics) Downsampled2() Intrinsics {
	return Intrinsics{
		Fx:         k.Fx / 2,
		Fy:         k.Fy / 2,
		Cx:         (k.Cx+0.5)/2 - 0.5,
		Cy:         (k.Cy+0.5)/2 - 0.5,
		Width:      k.Width / 2,
		Height:     k.Height / 2,
		Distortion: k.Distortion, // distortion is defined on normalised coordinates
	}
}

// Distort applies the distortion model to normalised image coordinates
// (x = X/Z, y = Y/Z).
func (k Intrinsics) Distort(x, y float64) (float64, float64) {
	k1, k2, p1, p2, k3 := k.Distortion[0], k.Distortion[1], k.Distortion[2], k.Distortion[3], k.Distortion[4]
	r2 := x*x + y*y
	radial := 1 + r2*(k1+r2*(k2+r2*k3))
	xd := x*radial + 2*p1*x*y + p2*(r2+2*x*x)
	yd := y*radial + p1*(r2+2*y*y) + 2*p2*x*y

	return xd, yd
}

// Undistort inverts Distort by fixed-point iteration. This converges well
// for the moderate distortion of typical machine-vision lenses.
func (k Intrinsics) Undistort(xd, yd float64) (float64, float64) {
	x, y := xd, yd
	for range 20 {
		dx, dy := k.Distort(x, y)
		ex, ey := dx-xd, dy-yd
		x -= ex
		y -= ey
		if ex*ex+ey*ey < 1e-24 {
			break
		}
	}
	return x, y
}

// FovX returns the horizontal field of view in radians.
func (k Intrinsics) FovX() float64 {
	return 2 * math.Atan(float64(k.Width)/(2*k.Fx))
}
