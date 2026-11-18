package image

import "image"

type Gray struct {
	Width  int
	Height int
	Pixels []float32
}

func NewGray(width, height int) *Gray {
	return &Gray{
		Width:  width,
		Height: height,
		Pixels: make([]float32, width*height),
	}
}

func (g *Gray) At(x, y int) float32 { return g.Pixels[y*g.Width+x] }

// Bilinear samples at sub-pixel (x, y). ok is false if the 2x2 neighbourhood
// leaves the image.
func (g *Gray) Bilinear(x, y float64) (float32, bool) {
	if x < 0 || y < 0 || x > float64(g.Width-1) || y > float64(g.Height-1) {
		return 0, false
	}

	x0, y0 := int(x), int(y)
	x1, y1 := x0+1, y0+1

	if x1 >= g.Width {
		x1 = x0
	}

	if y1 >= g.Height {
		y1 = y0
	}

	fx, fy := float32(x-float64(x0)), float32(y-float64(y0))
	r0 := g.Pixels[y0*g.Width:]
	r1 := g.Pixels[y1*g.Width:]
	top := r0[x0] + fx*(r0[x1]-r0[x0])
	bot := r1[x0] + fx*(r1[x1]-r1[x0])

	return top + fy*(bot-top), true
}

func (g *Gray) Downsample2() *Gray {
	out := NewGray(g.Width/2, g.Height/2)

	for y := 0; y < out.Height; y++ {
		for x := 0; x < out.Width; x++ {
			out.Pixels[y*out.Width+x] = 0.25 * (g.Pixels[(2*y)*g.Width+2*x] + g.Pixels[(2*y)*g.Width+2*x+1] +
				g.Pixels[(2*y+1)*g.Width+2*x] + g.Pixels[(2*y+1)*g.Width+2*x+1])
		}
	}

	return out
}

func (g *Gray) SavePNG(path string) error {
	out := image.NewGray(image.Rect(0, 0, g.Width, g.Height))

	for i, v := range g.Pixels {
		out.Pix[i] = uint8(clamp01(v)*255 + 0.5)
	}

	return writePNG(path, out)
}
