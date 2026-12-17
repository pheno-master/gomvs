package stereo

type Parameters struct {
	NumberOfNeighbors   int     // neighbour views matched against each reference view
	MinimumAngleDegrees float32 // neighbours need at least this angle between optical axes (baseline)
	MaximumAngleDegrees float32 // and at most this (overlap)
	NumberOfDepths      int     // depth hypotheses, uniform in inverse depth over the depth bounds
	Window              int     // NCC window radius in pixels (window is 2*Window+1 wide)
	TopK                int     // score of a depth = mean of the best TopK neighbour NCCs
	MinimumScore        float32 // pixels with a lower best score get no depth
	Subpixel            bool    // refine the best depth with a parabola through its neighbours
}

// minimumReferenceDeviation is the smallest standard deviation of the gray
// values (0..1) in a reference window; flatter windows have no texture to match.
const minimumReferenceDeviation = 0.01
