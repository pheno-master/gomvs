package segment

import "github.com/pheno-master/recon3d/src/internal/geometry/aabb"

type Parameters struct {
	Method           string
	HSVLow           [3]float32
	HSVHigh          [3]float32
	OpenRadius       int
	CloseRadius      int
	MinimumComponent int
	ROI              *aabb.AABB
}
