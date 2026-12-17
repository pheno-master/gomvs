package filter

type Parameters struct {
	MaximumRelativeDepthError float64 // |depth seen by neighbour - expected| / expected
	MaximumReprojectionPixels float64 // round trip reference -> neighbour -> reference, in pixels
	MinimumAgreeingViews      int     // neighbours that must agree for a depth to be kept
}
