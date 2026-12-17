package filter

import (
	"math"

	"github.com/pheno-master/gomvs/src/camera"
	"github.com/pheno-master/gomvs/src/dataset"
	"github.com/pheno-master/gomvs/src/geometry/vector"
	"github.com/pheno-master/gomvs/src/hull"
	"github.com/pheno-master/gomvs/src/image"
	"github.com/pheno-master/gomvs/src/parallel"
	"github.com/pheno-master/gomvs/src/stereo"
)

// GeometricConsistency keeps a depth only if enough neighbour depth maps agree
// with it. For each pixel, the 3D point is projected into a neighbour; the
// neighbour's depth there is lifted back to 3D and projected into the reference.
// The neighbour agrees if that round trip lands within MaximumReprojectionPixels
// and its depth differs by at most MaximumRelativeDepthError. Returns new maps.
func GeometricConsistency(maps []*stereo.DepthMap, frames []*dataset.Frame, neighbors [][]int, parameters Parameters) []*stereo.DepthMap {
	out := make([]*stereo.DepthMap, len(maps))

	parallel.For(len(maps), func(low, high int) {
		for r := low; r < high; r++ {
			out[r] = consistentDepths(r, maps, frames, neighbors[r], parameters)
		}
	})

	return out
}

func consistentDepths(r int, maps []*stereo.DepthMap, frames []*dataset.Frame, neighbors []int, parameters Parameters) *stereo.DepthMap {
	reference := maps[r]
	referenceCamera := frames[r].Camera
	out := stereo.NewDepthMap(reference.Width, reference.Height)

	for y := range reference.Height {
		for x := range reference.Width {
			i := y*reference.Width + x
			depth := float64(reference.Depth[i])
			if depth <= 0 {
				continue
			}

			point := referenceCamera.Unproject(float64(x), float64(y), depth)
			agreeing := 0

			for _, n := range neighbors {
				if agrees(point, x, y, depth, referenceCamera, frames[n], maps[n], parameters) {
					agreeing++
				}
			}

			if agreeing >= parameters.MinimumAgreeingViews {
				out.Depth[i] = reference.Depth[i]
				out.Score[i] = reference.Score[i]
			}
		}
	}

	return out
}

func agrees(point vector.Vector3D, x, y int, depth float64, referenceCamera camera.Camera, neighbor *dataset.Frame, neighborMap *stereo.DepthMap, parameters Parameters) bool {
	u, v, _, ok := neighbor.Camera.Project(point)
	if !ok {
		return false
	}

	nx, ny := int(math.Round(u)), int(math.Round(v))
	if nx < 0 || ny < 0 || nx >= neighborMap.Width || ny >= neighborMap.Height {
		return false
	}

	neighborDepth := float64(neighborMap.Depth[ny*neighborMap.Width+nx])
	if neighborDepth <= 0 {
		return false
	}

	back := neighbor.Camera.Unproject(u, v, neighborDepth)
	bu, bv, backDepth, ok := referenceCamera.Project(back)
	if !ok {
		return false
	}

	reprojection := math.Hypot(bu-float64(x), bv-float64(y))
	relativeError := math.Abs(backDepth-depth) / depth

	return reprojection <= parameters.MaximumReprojectionPixels && relativeError <= parameters.MaximumRelativeDepthError
}

// ApplyMask removes depths on the mask's background.
func ApplyMask(depthMap *stereo.DepthMap, mask *image.Mask) {
	for i := range depthMap.Depth {
		if mask.Pixels[i] == 0 {
			depthMap.Depth[i] = 0
			depthMap.Score[i] = 0
		}
	}
}

// ApplyDepthBounds removes depths outside the pixel's bounds (e.g. rendered
// from the visual hull).
func ApplyDepthBounds(depthMap *stereo.DepthMap, bounds *hull.DepthBounds) {
	for i, depth := range depthMap.Depth {
		if depth <= 0 {
			continue
		}

		if !bounds.Valid(i) || depth < bounds.Near[i] || depth > bounds.Far[i] {
			depthMap.Depth[i] = 0
			depthMap.Score[i] = 0
		}
	}
}
