package stereo

// integralImage holds running sums so that the sum over any window costs four
// lookups. Row y+1, column x+1 holds the sum of values[0..y][0..x].
type integralImage struct {
	width  int
	height int
	sums   []float64
}

func newIntegralImage(width, height int) *integralImage {
	return &integralImage{
		width:  width,
		height: height,
		sums:   make([]float64, (width+1)*(height+1)),
	}
}

// build fills the sums from values (width*height, row-major).
func (ii *integralImage) build(values []float32) {
	stride := ii.width + 1
	for y := range ii.height {
		var rowSum float64
		for x := range ii.width {
			rowSum += float64(values[y*ii.width+x])
			ii.sums[(y+1)*stride+x+1] = ii.sums[y*stride+x+1] + rowSum
		}
	}
}

// windowSum is the sum over the square window of the given radius around (x, y).
// The window must lie inside the image.
func (ii *integralImage) windowSum(x, y, radius int) float64 {
	stride := ii.width + 1
	x0, y0 := x-radius, y-radius
	x1, y1 := x+radius+1, y+radius+1

	return ii.sums[y1*stride+x1] - ii.sums[y0*stride+x1] - ii.sums[y1*stride+x0] + ii.sums[y0*stride+x0]
}
