package hull

import (
	"math"

	"github.com/pheno-master/gomvs/src/camera"
	"github.com/pheno-master/gomvs/src/geometry/aabb"
)

// DepthBounds limits the stereo search per pixel: depths (camera Z, metres)
// between Near and Far. A pixel with Far = 0 has no surface to search for.
type DepthBounds struct {
	Width  int
	Height int
	Near   []float32
	Far    []float32
}

func NewDepthBounds(width, height int) *DepthBounds {
	return &DepthBounds{
		Width:  width,
		Height: height,
		Near:   make([]float32, width*height),
		Far:    make([]float32, width*height),
	}
}

// Valid reports whether pixel i has a depth range.
func (b *DepthBounds) Valid(i int) bool {
	return b.Far[i] > 0 && b.Far[i] >= b.Near[i]
}

// Range returns the smallest Near and the largest Far over all valid pixels.
// ok is false if no pixel has a range.
func (b *DepthBounds) Range() (near, far float32, ok bool) {
	near, far = float32(math.Inf(1)), 0

	for i := range b.Far {
		if b.Valid(i) {
			near = min(near, b.Near[i])
			far = max(far, b.Far[i])
		}
	}

	return near, far, far > 0
}

// BoxBounds gives every pixel the same depth range: the depths of the box's
// corners as seen from the camera, widened by margin, and never nearer than
// minimumDepth. The minimum matters when the camera is beside or inside the box:
// its nearest corner is then behind the camera, and a range starting near zero
// would waste the inverse-depth samples on depths nothing can be at.
func BoxBounds(c camera.Camera, box aabb.AABB, margin, minimumDepth float32) *DepthBounds {
	near, far := math.Inf(1), math.Inf(-1)
	for _, corner := range box.Corners() {
		depth := c.WorldToCam.TransformPoint(corner).Z
		near = min(near, depth)
		far = max(far, depth)
	}

	bounds := NewDepthBounds(c.K.Width, c.K.Height)
	if far <= 0 {
		return bounds
	}

	nearValue := max(float32(near)-margin, minimumDepth)
	farValue := float32(far) + margin
	for i := range bounds.Far {
		bounds.Near[i] = nearValue
		bounds.Far[i] = farValue
	}

	return bounds
}
