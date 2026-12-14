package image

import (
	"fmt"
	"image"
	_ "image/jpeg" // registers the JPEG decoder for image.Decode (PNG is registered by image/png in helpers.go)
	"os"

	"github.com/pheno-master/recon3d/src/camera"
	"github.com/pheno-master/recon3d/src/parallel"
)

type RGB struct {
	Width  int
	Height int
	Pixels []uint8
}

func NewRGB(width, height int) *RGB {
	return &RGB{
		Width:  width,
		Height: height,
		Pixels: make([]uint8, 3*width*height),
	}
}

func LoadRGB(path string) (*RGB, error) {
	file, err := os.Open(path)
	if err != nil {
		return nil, err
	}

	defer file.Close()

	src, _, err := image.Decode(file)
	if err != nil {
		return nil, fmt.Errorf("decode %s: %w", path, err)
	}

	b := src.Bounds()
	out := NewRGB(b.Dx(), b.Dy())

	switch s := src.(type) {
	case *image.RGBA:
		for y := 0; y < out.Height; y++ {
			row := s.Pix[y*s.Stride:]
			for x := 0; x < out.Width; x++ {
				i := 3 * (y*out.Width + x)
				out.Pixels[i], out.Pixels[i+1], out.Pixels[i+2] = row[4*x], row[4*x+1], row[4*x+2]
			}
		}
		return out, nil
	case *image.NRGBA:
		for y := 0; y < out.Height; y++ {
			row := s.Pix[y*s.Stride:]
			for x := 0; x < out.Width; x++ {
				i := 3 * (y*out.Width + x)
				out.Pixels[i], out.Pixels[i+1], out.Pixels[i+2] = row[4*x], row[4*x+1], row[4*x+2]
			}
		}
		return out, nil
	}

	for y := 0; y < out.Height; y++ {
		for x := 0; x < out.Width; x++ {
			r, g, bl, _ := src.At(b.Min.X+x, b.Min.Y+y).RGBA()
			i := 3 * (y*out.Width + x)
			out.Pixels[i], out.Pixels[i+1], out.Pixels[i+2] = uint8(r>>8), uint8(g>>8), uint8(bl>>8)
		}
	}

	return out, nil
}

func (m *RGB) At(x, y int) (r, g, b uint8) {
	i := 3 * (y*m.Width + x)
	return m.Pixels[i], m.Pixels[i+1], m.Pixels[i+2]
}

func (m *RGB) Set(x, y int, r, g, b uint8) {
	if x < 0 || y < 0 || x >= m.Width || y >= m.Height {
		return
	}
	i := 3 * (y*m.Width + x)
	m.Pixels[i], m.Pixels[i+1], m.Pixels[i+2] = r, g, b
}

func (m *RGB) Clone() *RGB {
	c := NewRGB(m.Width, m.Height)
	copy(c.Pixels, m.Pixels)
	return c
}

// Luma weights of ITU-R BT.601, used to convert colour to grey.
const (
	lumaRed   = 0.299
	lumaGreen = 0.587
	lumaBlue  = 0.114
)

// ToGray converts to grey in [0, 1] with the BT.601 luma weights.
func (m *RGB) ToGray() *Gray {
	g := NewGray(m.Width, m.Height)

	parallel.For(m.Height, func(low, high int) {
		for i := low * m.Width; i < high*m.Width; i++ {
			red, green, blue := float32(m.Pixels[3*i]), float32(m.Pixels[3*i+1]), float32(m.Pixels[3*i+2])
			g.Pixels[i] = (lumaRed*red + lumaGreen*green + lumaBlue*blue) / 255
		}
	})

	return g
}

func (m *RGB) Remap(um *camera.UndistortMap) *RGB {
	out := NewRGB(um.Width, um.Height)
	parallel.For(um.Height, func(low, high int) {
		for v := low; v < high; v++ {
			for u := 0; u < um.Width; u++ {
				i := v*um.Width + u

				sx, sy := float64(um.SourceX[i]), float64(um.SourceY[i])
				if !insidePixelArea(sx, m.Width) || !insidePixelArea(sy, m.Height) {
					continue
				}

				// A source a hair outside the outer pixel centres (rounding,
				// e.g. fused multiply-add on arm64) samples the border pixel.
				sx = min(max(sx, 0), float64(m.Width-1))
				sy = min(max(sy, 0), float64(m.Height-1))
				x0, y0 := int(sx), int(sy)
				x1, y1 := min(x0+1, m.Width-1), min(y0+1, m.Height-1)
				fx, fy := sx-float64(x0), sy-float64(y0)
				w00 := (1 - fx) * (1 - fy)
				w10 := fx * (1 - fy)
				w01 := (1 - fx) * fy
				w11 := fx * fy

				for c := 0; c < 3; c++ {
					val := w00*float64(m.Pixels[3*(y0*m.Width+x0)+c]) +
						w10*float64(m.Pixels[3*(y0*m.Width+x1)+c]) +
						w01*float64(m.Pixels[3*(y1*m.Width+x0)+c]) +
						w11*float64(m.Pixels[3*(y1*m.Width+x1)+c])
					out.Pixels[3*i+c] = uint8(val + 0.5)
				}
			}
		}
	})

	return out
}

// insidePixelArea reports whether coordinate c lies on an image of the given
// size. Pixel centres are at 0 .. size-1, and each pixel covers ±0.5 around
// its centre (the same convention as camera.ProjectCam).
func insidePixelArea(c float64, size int) bool {
	return c >= -0.5 && c < float64(size)-0.5
}

func (m *RGB) Downsample2() *RGB {
	out := NewRGB(m.Width/2, m.Height/2)

	for y := 0; y < out.Height; y++ {
		for x := 0; x < out.Width; x++ {
			for c := 0; c < 3; c++ {
				s := int(m.Pixels[3*((2*y)*m.Width+2*x)+c]) + int(m.Pixels[3*((2*y)*m.Width+2*x+1)+c]) +
					int(m.Pixels[3*((2*y+1)*m.Width+2*x)+c]) + int(m.Pixels[3*((2*y+1)*m.Width+2*x+1)+c])
				out.Pixels[3*(y*out.Width+x)+c] = uint8((s + 2) / 4)
			}
		}
	}

	return out
}

func (m *RGB) DrawLine(x0, y0, x1, y1 int, r, g, b uint8) {
	dx, dy := abs(x1-x0), -abs(y1-y0)
	sx, sy := 1, 1

	if x0 > x1 {
		sx = -1
	}

	if y0 > y1 {
		sy = -1
	}

	e := dx + dy

	// Guard against huge lines from points projected far outside the image.
	for steps := 0; steps < 4*(m.Width+m.Height) || steps < dx-dy+1; steps++ {
		m.Set(x0, y0, r, g, b)
		if x0 == x1 && y0 == y1 {
			return
		}

		e2 := 2 * e
		if e2 >= dy {
			e += dy
			x0 += sx
		}

		if e2 <= dx {
			e += dx
			y0 += sy
		}
	}
}

func (m *RGB) DrawThickLine(x0, y0, x1, y1, width int, r, g, b uint8) {
	h := width / 2

	for oy := -h; oy <= h; oy++ {
		for ox := -h; ox <= h; ox++ {
			m.DrawLine(x0+ox, y0+oy, x1+ox, y1+oy, r, g, b)
		}
	}
}

func (m *RGB) DrawCross(x, y, s int, r, g, b uint8) {
	m.DrawThickLine(x-s, y, x+s, y, 3, r, g, b)
	m.DrawThickLine(x, y-s, x, y+s, 3, r, g, b)
}

func (m *RGB) SavePNG(path string) error {
	out := image.NewRGBA(image.Rect(0, 0, m.Width, m.Height))

	for i := 0; i < m.Width*m.Height; i++ {
		out.Pix[4*i], out.Pix[4*i+1], out.Pix[4*i+2], out.Pix[4*i+3] = m.Pixels[3*i], m.Pixels[3*i+1], m.Pixels[3*i+2], 255
	}

	return writePNG(path, out)
}
