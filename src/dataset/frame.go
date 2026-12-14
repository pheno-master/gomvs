package dataset

import (
	"fmt"

	"github.com/pheno-master/recon3d/src/camera"
	"github.com/pheno-master/recon3d/src/image"
)

// Frame is one captured image with its pose.
type Frame struct {
	ID        int
	Stamp     float64
	ImagePath string // absolute path
	MaskPath  string // absolute path, empty if none
	Camera    camera.Camera

	// Filled by LoadImages.
	Color *image.RGB // nil unless LoadOptions.KeepColor
	Gray  *image.Gray
	Mask  *image.Mask // nil unless a mask file exists and LoadOptions.LoadMasks
}

func (f *Frame) load(um *camera.UndistortMap, k camera.Intrinsics, opt LoadOptions) error {
	rgb, err := image.LoadRGB(f.ImagePath)
	if err != nil {
		return err
	}

	raw := f.Camera.K
	if rgb.Width != raw.Width || rgb.Height != raw.Height {
		return fmt.Errorf("image is %dx%d, intrinsics say %dx%d", rgb.Width, rgb.Height, raw.Width, raw.Height)
	}

	if um != nil {
		rgb = rgb.Remap(um)
	}

	for s := opt.Scale; s > 1; s /= 2 {
		rgb = rgb.Downsample2()
	}

	f.Gray = rgb.ToGray()
	if opt.KeepColor {
		f.Color = rgb
	}

	if opt.LoadMasks && f.MaskPath != "" {
		m, err := image.LoadMask(f.MaskPath)
		if err != nil {
			return err
		}

		if um != nil {
			m = m.Remap(um)
		}

		for s := opt.Scale; s > 1; s /= 2 {
			m = m.Downsample2()
		}

		f.Mask = m
	}

	f.Camera = f.Camera.WithIntrinsics(k)
	return nil
}
