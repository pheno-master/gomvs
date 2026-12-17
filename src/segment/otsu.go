package segment

import "github.com/pheno-master/gomvs/src/image"

// otsuBins is the number of histogram bins between the image's minimum and maximum.
const otsuBins = 256

// Otsu returns the threshold that best separates the gray values into two
// classes (maximum between-class variance). Pixels above it are foreground.
func Otsu(g *image.Gray) float32 {
	if len(g.Pixels) == 0 {
		return 0
	}

	minimum, maximum := g.Pixels[0], g.Pixels[0]
	for _, v := range g.Pixels {
		minimum = min(minimum, v)
		maximum = max(maximum, v)
	}

	if maximum == minimum {
		return minimum
	}

	binWidth := (maximum - minimum) / otsuBins
	var histogram [otsuBins]float64
	for _, v := range g.Pixels {
		bin := min(int((v-minimum)/binWidth), otsuBins-1)
		histogram[bin]++
	}

	total := float64(len(g.Pixels))
	var sumAll float64
	for i, count := range histogram {
		sumAll += float64(i) * count
	}

	var weightBackground, sumBackground, bestVariance float64
	bestBin := 0

	for i, count := range histogram {
		weightBackground += count
		if weightBackground == 0 {
			continue
		}

		weightForeground := total - weightBackground
		if weightForeground == 0 {
			break
		}

		sumBackground += float64(i) * count
		meanBackground := sumBackground / weightBackground
		meanForeground := (sumAll - sumBackground) / weightForeground
		variance := weightBackground * weightForeground * (meanBackground - meanForeground) * (meanBackground - meanForeground)

		if variance > bestVariance {
			bestVariance = variance
			bestBin = i
		}
	}

	return minimum + float32(bestBin+1)*binWidth
}
