package segment

import "github.com/pheno-master/gomvs/src/image"

// Dilate grows the foreground by radius pixels (square window).
func Dilate(mask *image.Mask, radius int) *image.Mask {
	return filterSquare(mask, radius, func(foreground, inside int) bool {
		return foreground > 0
	})
}
