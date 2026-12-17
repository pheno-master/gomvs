package pipeline

// Stages switches the optional parts of the pipeline on and off.
type Stages struct {
	Hull        bool // carve a visual hull from the masks (needs segmentation or mask files)
	Stereo      bool // plane-sweep depth maps
	HullBounds  bool // limit the stereo search to the hull (otherwise the plant box)
	Consistency bool // keep only depths that neighbouring depth maps agree with
	MaskDepths  bool // remove depths on the mask's background
}
