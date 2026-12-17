package segment

import (
	"github.com/pheno-master/gomvs/src/image"
	"github.com/pheno-master/gomvs/src/parallel"
)

// ExcessGreen returns 2g - r - b on chromatic coordinates (r, g, b divided by
// r + g + b), which is high for vegetation and near zero for grey, white and
// black backgrounds. Values lie in [-1, 2]; black pixels give 0.
func ExcessGreen(rgb *image.RGB) *image.Gray {
	out := image.NewGray(rgb.Width, rgb.Height)

	parallel.For(rgb.Height, func(low, high int) {
		for i := low * rgb.Width; i < high*rgb.Width; i++ {
			red := float32(rgb.Pixels[3*i])
			green := float32(rgb.Pixels[3*i+1])
			blue := float32(rgb.Pixels[3*i+2])

			sum := red + green + blue
			if sum == 0 {
				continue
			}

			out.Pixels[i] = (2*green - red - blue) / sum
		}
	})

	return out
}
