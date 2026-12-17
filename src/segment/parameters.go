package segment

import "github.com/pheno-master/gomvs/src/geometry/aabb"

// Segmentation methods.
const (
	MethodExcessGreen = "excess_green" // excess green index, Otsu threshold
	MethodHSV         = "hsv"          // HSVLow..HSVHigh range
)

type Parameters struct {
	Method           string     // MethodExcessGreen or MethodHSV; empty means no segmentation
	HSVLow           [3]float32 // hue (degrees), saturation, value
	HSVHigh          [3]float32
	OpenRadius       int        // removes specks smaller than this (pixels)
	CloseRadius      int        // fills holes smaller than this (pixels)
	MinimumComponent int        // removes regions with fewer pixels
	ROI              *aabb.AABB // if set, pixels outside the image rectangle of this box are background
}
