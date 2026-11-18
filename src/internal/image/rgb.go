package image

import (
	"github.com/pheno-master/recon3d/src/internal/camera"
	"github.com/pheno-master/recon3d/src/utils"
)

type RGB struct {
	Width  int
	Height int
	Pixels []float32
}

func LoadRGB(path string) (*RGB, error) {
	return nil, nil
}

func (rgb *RGB) ToGray() *Gray {
	if rgb == nil || len(rgb.Pixels) != rgb.Width*rgb.Height*3 {
		return nil
	}

	gray := &Gray{
		Width:  rgb.Width,
		Height: rgb.Height,
		Pixels: make([]float32, rgb.Width*rgb.Height),
	}

	for y := 0; y < rgb.Height; y++ {
		for x := 0; x < rgb.Width; x++ {
			r := rgb.Pixels[(y*rgb.Width+x)*3]
			g := rgb.Pixels[(y*rgb.Width+x)*3+1]
			b := rgb.Pixels[(y*rgb.Width+x)*3+2]

			gray.Pixels[y*rgb.Width+x] = utils.RED_INTENSITY*r + utils.GREEN_INTENSITY*g + utils.BLUE_INTENSITY*b
		}
	}

	return gray
}

func (rgb *RGB) Remap(undistortMap *camera.UndistortMap) *RGB {
	if rgb == nil || undistortMap == nil {
		return nil
	}

	newRGB := &RGB{
		Width:  len(undistortMap.MapX[0]),
		Height: len(undistortMap.MapX),
		Pixels: make([]float32, len(undistortMap.MapX)*len(undistortMap.MapX[0])*3),
	}

	for y := 0; y < newRGB.Height; y++ {
		for x := 0; x < newRGB.Width; x++ {
			mapX := undistortMap.MapX[y][x]
			mapY := undistortMap.MapY[y][x]

			if mapX >= 0 && mapX < float32(rgb.Width-1) && mapY >= 0 && mapY < float32(rgb.Height-1) {
				r := rgb.Bilinear(mapX, mapY, 0)
				g := rgb.Bilinear(mapX, mapY, 1)
				b := rgb.Bilinear(mapX, mapY, 2)

				newRGB.Pixels[(y*newRGB.Width+x)*3] = r
				newRGB.Pixels[(y*newRGB.Width+x)*3+1] = g
				newRGB.Pixels[(y*newRGB.Width+x)*3+2] = b
			}
		}
	}

	return newRGB
}

func (rgb *RGB) Bilinear(x, y float32, channel int) float32 {
	x0 := int(x)
	y0 := int(y)
	x1 := x0 + 1
	y1 := y0 + 1

	if x0 < 0 || x1 >= rgb.Width || y0 < 0 || y1 >= rgb.Height {
		return 0
	}

	dx := x - float32(x0)
	dy := y - float32(y0)

	p00 := rgb.Pixels[(y0*rgb.Width+x0)*3+channel]
	p10 := rgb.Pixels[(y0*rgb.Width+x1)*3+channel]
	p01 := rgb.Pixels[(y1*rgb.Width+x0)*3+channel]
	p11 := rgb.Pixels[(y1*rgb.Width+x1)*3+channel]

	return (1-dx)*(1-dy)*p00 + dx*(1-dy)*p10 + (1-dx)*dy*p01 + dx*dy*p11
}
