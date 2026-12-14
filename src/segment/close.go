package segment

import "github.com/pheno-master/recon3d/src/image"

// Close is a dilation followed by an erosion: it fills holes and gaps
// smaller than the radius.
func Close(mask *image.Mask, radius int) *image.Mask {
	return Erode(Dilate(mask, radius), radius)
}
