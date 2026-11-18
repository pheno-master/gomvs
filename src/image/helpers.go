package image

import (
	"image"
	"image/color"
	"image/png"
	"os"
)

func SaveDepthPNG(path string, depth []float32, w, h int, near, far float32) error {
	out := image.NewGray(image.Rect(0, 0, w, h))

	for i, d := range depth {
		if d <= 0 {
			continue
		}

		t := 1 - (d-near)/(far-near)
		out.SetGray(i%w, i/w, color.Gray{Y: uint8(30 + clamp01(t)*225)})
	}

	return writePNG(path, out)
}

func writePNG(path string, im image.Image) error {
	f, err := os.Create(path)
	if err != nil {
		return err
	}

	if err := png.Encode(f, im); err != nil {
		f.Close()
		return err
	}

	return f.Close()
}

func clamp01(v float32) float32 {
	if v < 0 {
		return 0
	}

	if v > 1 {
		return 1
	}

	return v
}

func abs(x int) int {
	if x < 0 {
		return -x
	}

	return x
}
