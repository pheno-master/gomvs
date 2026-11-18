package dataset

import (
	"github.com/pheno-master/recon3d/src/internal/camera"
	"github.com/pheno-master/recon3d/src/internal/image"
)

type Frame struct {
	ID        int
	Stamp     float64
	ImagePath string
	Camera    camera.Camera
	Color     *image.RGB
	Gray      *image.Gray
	Mask      *image.Mask
}
