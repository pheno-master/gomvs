package segment

import "github.com/pheno-master/gomvs/src/image"

// filterSquare applies a square (2*radius+1)^2 window in two separable passes.
// keep decides from the foreground count and the number of in-image pixels of
// the window whether the output pixel is foreground. Pixels outside the image
// are not counted, so the border is neither eroded nor grown by it.
func filterSquare(mask *image.Mask, radius int, keep func(foreground, inside int) bool) *image.Mask {
	if radius <= 0 {
		out := image.NewMask(mask.Width, mask.Height)
		copy(out.Pixels, mask.Pixels)
		return out
	}

	width, height := mask.Width, mask.Height
	horizontal := image.NewMask(width, height)

	// Pass 1: along rows; a pixel is "foreground" if the row window passes.
	counts := make([]int, width+1)
	for y := range height {
		row := mask.Pixels[y*width : (y+1)*width]
		for x := range width {
			counts[x+1] = counts[x] + int(row[x])
		}

		for x := range width {
			low, high := max(0, x-radius), min(width, x+radius+1)
			if keep(counts[high]-counts[low], high-low) {
				horizontal.Pixels[y*width+x] = 1
			}
		}
	}

	// Pass 2: along columns of the first pass.
	out := image.NewMask(width, height)
	counts = make([]int, height+1)
	for x := range width {
		for y := range height {
			counts[y+1] = counts[y] + int(horizontal.Pixels[y*width+x])
		}

		for y := range height {
			low, high := max(0, y-radius), min(height, y+radius+1)
			if keep(counts[high]-counts[low], high-low) {
				out.Pixels[y*width+x] = 1
			}
		}
	}

	return out
}
