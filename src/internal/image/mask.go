package image

type Mask struct {
	Width  int
	Height int
	Pixels []uint8
}

func SaveDepthPNG(path string, d []float32, width, height int, far float32) error {
	return nil
}

func SaveMaskPNG(path string, mask *Mask) error {
	return nil
}
