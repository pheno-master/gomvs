package segment

import "github.com/pheno-master/gomvs/src/image"

// Threshold marks every pixel brighter than threshold as foreground.
func Threshold(gray *image.Gray, threshold float32) *image.Mask {
	mask := image.NewMask(gray.Width, gray.Height)
	for i, v := range gray.Pixels {
		if v > threshold {
			mask.Pixels[i] = 1
		}
	}

	return mask
}
