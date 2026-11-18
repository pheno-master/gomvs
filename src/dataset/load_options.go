package dataset

// LoadOptions controls how images are prepared.
type LoadOptions struct {
	Scale     int  // 1, 2, 4, ... (power of two) downsampling factor
	KeepColor bool // keep the RGB image (needed for segmentation and coloured clouds)
	LoadMasks bool // load masks/ files if present
}
