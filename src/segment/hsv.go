package segment

import "github.com/pheno-master/gomvs/src/image"

// toHSV converts one RGB pixel to hue in degrees [0, 360), saturation and value in [0, 1].
func toHSV(red, green, blue uint8) (hue, saturation, value float32) {
	r, g, b := float32(red)/255, float32(green)/255, float32(blue)/255
	maximum := max(r, g, b)
	minimum := min(r, g, b)
	chroma := maximum - minimum
	value = maximum

	if maximum > 0 {
		saturation = chroma / maximum
	}

	if chroma == 0 {
		return 0, saturation, value
	}

	switch maximum {
	case r:
		hue = 60 * (g - b) / chroma
	case g:
		hue = 60 * (2 + (b-r)/chroma)
	default:
		hue = 60 * (4 + (r-g)/chroma)
	}

	if hue < 0 {
		hue += 360
	}

	return hue, saturation, value
}

// HSVRange marks pixels whose hue, saturation and value all lie within
// [low, high] (hue in degrees, saturation and value in [0, 1]).
func HSVRange(rgb *image.RGB, low, high [3]float32) *image.Mask {
	mask := image.NewMask(rgb.Width, rgb.Height)

	for i := range mask.Pixels {
		hue, saturation, value := toHSV(rgb.Pixels[3*i], rgb.Pixels[3*i+1], rgb.Pixels[3*i+2])
		inside := hue >= low[0] && hue <= high[0] &&
			saturation >= low[1] && saturation <= high[1] &&
			value >= low[2] && value <= high[2]

		if inside {
			mask.Pixels[i] = 1
		}
	}

	return mask
}
