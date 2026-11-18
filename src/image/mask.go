package image

import (
	"image"
	"math"

	"github.com/pheno-master/recon3d/src/camera"
)

type Mask struct {
	Width  int
	Height int
	Pixels []uint8
}

func NewMask(width, height int) *Mask {
	return &Mask{
		Width:  width,
		Height: height,
		Pixels: make([]uint8, width*height),
	}
}

func LoadMask(path string) (*Mask, error) {
	rgb, err := LoadRGB(path)
	if err != nil {
		return nil, err
	}

	m := NewMask(rgb.Width, rgb.Height)
	for i := range m.Pixels {
		if rgb.Pixels[3*i] >= 128 || rgb.Pixels[3*i+1] >= 128 || rgb.Pixels[3*i+2] >= 128 {
			m.Pixels[i] = 1
		}
	}

	return m, nil
}

func (m *Mask) At(x, y int) bool {
	if x < 0 || y < 0 || x >= m.Width || y >= m.Height {
		return false
	}

	return m.Pixels[y*m.Width+x] != 0
}

// Count returns the number of foreground pixels.
func (m *Mask) Count() int {
	n := 0
	for _, v := range m.Pixels {
		if v != 0 {
			n++
		}
	}

	return n
}

func (m *Mask) Remap(um *camera.UndistortMap) *Mask {
	out := NewMask(um.Width, um.Height)

	for i := range out.Pixels {
		x := int(math.Round(float64(um.SourceX[i])))
		y := int(math.Round(float64(um.SourceY[i])))

		if m.At(x, y) {
			out.Pixels[i] = 1
		}
	}

	return out
}

func (m *Mask) Downsample2() *Mask {
	out := NewMask(m.Width/2, m.Height/2)

	for y := 0; y < out.Height; y++ {
		for x := 0; x < out.Width; x++ {
			n := 0
			r := [4]uint8{
				m.Pixels[(2*y)*m.Width+2*x],
				m.Pixels[(2*y)*m.Width+2*x+1],
				m.Pixels[(2*y+1)*m.Width+2*x],
				m.Pixels[(2*y+1)*m.Width+2*x+1],
			}

			for _, p := range r {
				if p != 0 {
					n++
				}
			}

			if n >= 2 {
				out.Pixels[y*out.Height+x] = 1
			}
		}
	}

	return out
}

func (m *Mask) SavePNG(path string) error {
	out := image.NewGray(image.Rect(0, 0, m.Width, m.Height))

	for i, v := range m.Pixels {
		if v != 0 {
			out.Pix[i] = 255
		}
	}

	return writePNG(path, out)
}
