package segment

import "github.com/pheno-master/recon3d/src/image"

// Open is an erosion followed by a dilation: it removes specks smaller than
// the radius and keeps larger shapes.
func Open(mask *image.Mask, radius int) *image.Mask {
	return Dilate(Erode(mask, radius), radius)
}
