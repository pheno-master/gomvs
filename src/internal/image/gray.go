package image

type Gray struct {
	Width  int
	Height int
	Pixels []float32
}

func (g *Gray) At(x, y int) float32 {
	if x < 0 || x >= g.Width || y < 0 || y >= g.Height {
		return 0
	}

	return g.Pixels[y*g.Width+x]
}

func (g *Gray) Bilinear(x, y float64) float32 {
	x0 := int(x)
	y0 := int(y)
	x1 := x0 + 1
	y1 := y0 + 1

	if x0 < 0 || x1 >= g.Width || y0 < 0 || y1 >= g.Height {
		return 0
	}

	dx := float32(x - float64(x0))
	dy := float32(y - float64(y0))

	p00 := g.At(x0, y0)
	p10 := g.At(x1, y0)
	p01 := g.At(x0, y1)
	p11 := g.At(x1, y1)

	return (1-dx)*(1-dy)*p00 + dx*(1-dy)*p10 + (1-dx)*dy*p01 + dx*dy*p11
}

func (g *Gray) Downsample(factor int) *Gray {
	if factor <= 0 {
		return nil
	}

	newWidth := g.Width / factor
	newHeight := g.Height / factor
	newPixels := make([]float32, newWidth*newHeight)

	for y := 0; y < newHeight; y++ {
		for x := 0; x < newWidth; x++ {
			sum := float32(0)
			count := 0

			for dy := 0; dy < factor; dy++ {
				for dx := 0; dx < factor; dx++ {
					px := x*factor + dx
					py := y*factor + dy

					if px < g.Width && py < g.Height {
						sum += g.At(px, py)
						count++
					}
				}
			}

			if count > 0 {
				newPixels[y*newWidth+x] = sum / float32(count)
			}
		}
	}

	return &Gray{
		Width:  newWidth,
		Height: newHeight,
		Pixels: newPixels,
	}
}
