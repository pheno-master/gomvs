package segment

import (
	"fmt"
	"math"

	"github.com/pheno-master/gomvs/src/dataset"
	"github.com/pheno-master/gomvs/src/image"
)

// Segment returns the plant mask of a frame: colour classification, then
// opening, closing and removal of small regions. The frame must have its
// colour image loaded (LoadOptions.KeepColor).
func Segment(frame *dataset.Frame, parameters Parameters) (*image.Mask, error) {
	if frame.Color == nil {
		return nil, fmt.Errorf("frame %d: no colour image (load with KeepColor)", frame.ID)
	}

	var mask *image.Mask
	switch parameters.Method {
	case MethodExcessGreen:
		excessGreen := ExcessGreen(frame.Color)
		mask = Threshold(excessGreen, Otsu(excessGreen))
	case MethodHSV:
		mask = HSVRange(frame.Color, parameters.HSVLow, parameters.HSVHigh)
	default:
		return nil, fmt.Errorf("unknown segmentation method %q", parameters.Method)
	}

	mask = Open(mask, parameters.OpenRadius)
	mask = Close(mask, parameters.CloseRadius)

	if parameters.MinimumComponent > 0 {
		mask = KeepLargeComponents(mask, parameters.MinimumComponent)
	}

	if parameters.ROI != nil {
		clipToROI(mask, frame, parameters)
	}

	return mask, nil
}

// clipToROI clears every pixel outside the image rectangle that the ROI box projects to.
func clipToROI(mask *image.Mask, frame *dataset.Frame, parameters Parameters) {
	minimumX, minimumY := math.Inf(1), math.Inf(1)
	maximumX, maximumY := math.Inf(-1), math.Inf(-1)

	for _, corner := range parameters.ROI.Corners() {
		u, v, depth, _ := frame.Camera.Project(corner)
		if depth <= 0 {
			return // box partly behind the camera: keep the whole mask
		}

		minimumX, maximumX = min(minimumX, u), max(maximumX, u)
		minimumY, maximumY = min(minimumY, v), max(maximumY, v)
	}

	for y := range mask.Height {
		for x := range mask.Width {
			fx, fy := float64(x), float64(y)
			if fx < minimumX || fx > maximumX || fy < minimumY || fy > maximumY {
				mask.Pixels[y*mask.Width+x] = 0
			}
		}
	}
}
