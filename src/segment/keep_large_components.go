package segment

import "github.com/pheno-master/gomvs/src/image"

// KeepLargeComponents removes every 8-connected foreground region smaller than
// minSize pixels.
func KeepLargeComponents(mask *image.Mask, minSize int) *image.Mask {
	width, height := mask.Width, mask.Height
	out := image.NewMask(width, height)
	visited := make([]bool, len(mask.Pixels))
	var component, stack []int

	for start, v := range mask.Pixels {
		if v == 0 || visited[start] {
			continue
		}

		component = component[:0]
		stack = append(stack[:0], start)
		visited[start] = true

		for len(stack) > 0 {
			i := stack[len(stack)-1]
			stack = stack[:len(stack)-1]
			component = append(component, i)
			x, y := i%width, i/width

			for dy := -1; dy <= 1; dy++ {
				for dx := -1; dx <= 1; dx++ {
					nx, ny := x+dx, y+dy
					if nx < 0 || ny < 0 || nx >= width || ny >= height {
						continue
					}

					j := ny*width + nx
					if mask.Pixels[j] != 0 && !visited[j] {
						visited[j] = true
						stack = append(stack, j)
					}
				}
			}
		}

		if len(component) >= minSize {
			for _, i := range component {
				out.Pixels[i] = 1
			}
		}
	}

	return out
}
