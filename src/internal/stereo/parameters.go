package stereo

type Parameters struct {
	NumberOfNeighbors   int
	MinimumAngleDegrees float32
	MaximumAngleDegrees float32
	NumberOfDepths      int
	Window              int
	TopK                int
	MinimumScore        float32
	Subpixel            bool
}
