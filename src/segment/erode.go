package segment

import "github.com/pheno-master/gomvs/src/image"

// Erode shrinks the foreground by radius pixels (square window). Pixels outside
// the image do not count, so a plant touching the border is not eaten away there.
func Erode(mask *image.Mask, radius int) *image.Mask {
	return filterSquare(mask, radius, func(foreground, inside int) bool {
		return foreground == inside
	})
}
