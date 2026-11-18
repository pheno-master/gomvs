package camera

// UndistortMap stores, for every pixel of the undistorted output image, the
// (sub-pixel) location to sample in the original distorted image.
type UndistortMap struct {
	Width   int
	Height  int
	SourceX []float32
	SourceY []float32
	Output  Intrinsics // intrinsics of the undistorted image (zero distortion)
}

// BuildUndistortMap precomputes the remap for k. The output image keeps the
// same size and the same fx, fy, cx, cy as the input; only distortion is
// removed. Build it once per dataset and reuse it for every image.
func BuildUndistortMap(k Intrinsics) *UndistortMap {
	m := &UndistortMap{
		Width:   k.Width,
		Height:  k.Height,
		SourceX: make([]float32, k.Width*k.Height),
		SourceY: make([]float32, k.Width*k.Height),
		Output:  k.Undistorted(),
	}
	for v := 0; v < k.Height; v++ {
		for u := 0; u < k.Width; u++ {
			x := (float64(u) - k.Cx) / k.Fx
			y := (float64(v) - k.Cy) / k.Fy
			xd, yd := k.Distort(x, y)
			i := v*k.Width + u
			m.SourceX[i] = float32(k.Fx*xd + k.Cx)
			m.SourceY[i] = float32(k.Fy*yd + k.Cy)
		}
	}
	return m
}
