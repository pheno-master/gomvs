package stereo

import (
	"math"
	"sort"

	"github.com/pheno-master/gomvs/src/dataset"
	"github.com/pheno-master/gomvs/src/geometry/matrix"
	"github.com/pheno-master/gomvs/src/geometry/vector"
	"github.com/pheno-master/gomvs/src/hull"
	"github.com/pheno-master/gomvs/src/parallel"
)

// DepthMap holds, per pixel of a view, the depth (camera Z in metres, 0 if
// none) and the matching score of that depth.
type DepthMap struct {
	Width  int
	Height int
	Depth  []float32
	Score  []float32
}

func NewDepthMap(width, height int) *DepthMap {
	return &DepthMap{
		Width:  width,
		Height: height,
		Depth:  make([]float32, width*height),
		Score:  make([]float32, width*height),
	}
}

// Clone returns a copy.
func (d *DepthMap) Clone() *DepthMap {
	out := NewDepthMap(d.Width, d.Height)
	copy(out.Depth, d.Depth)
	copy(out.Score, d.Score)

	return out
}

// ValidCount is the number of pixels with a depth.
func (d *DepthMap) ValidCount() int {
	count := 0
	for _, depth := range d.Depth {
		if depth > 0 {
			count++
		}
	}

	return count
}

// SelectNeighbors returns up to NumberOfNeighbors views whose optical axes are
// between MinimumAngleDegrees and MaximumAngleDegrees from the reference's,
// smallest angle first (most overlap that still has a baseline).
func SelectNeighbors(frames []*dataset.Frame, reference int, parameters Parameters) []int {
	type candidate struct {
		index int
		angle float64
	}

	referenceDirection := frames[reference].Camera.ViewDirection()
	var candidates []candidate

	for i, f := range frames {
		if i == reference {
			continue
		}

		angle := vector.AngleBetween(referenceDirection, f.Camera.ViewDirection()) * 180 / math.Pi
		if angle >= float64(parameters.MinimumAngleDegrees) && angle <= float64(parameters.MaximumAngleDegrees) {
			candidates = append(candidates, candidate{index: i, angle: angle})
		}
	}

	sort.Slice(candidates, func(a, b int) bool { return candidates[a].angle < candidates[b].angle })

	var out []int
	for i := 0; i < len(candidates) && i < parameters.NumberOfNeighbors; i++ {
		out = append(out, candidates[i].index)
	}

	return out
}

// PlaneSweep computes the reference view's depth map by sweeping fronto-parallel
// planes through the depth bounds. For every depth, each neighbour image is
// warped into the reference view through the plane's homography and compared
// with NCC over a square window; a depth's score is the mean of the TopK best
// neighbour scores. All frames need their gray images loaded (undistorted).
func PlaneSweep(referenceFrame *dataset.Frame, neighborFrames []*dataset.Frame, depthBounds *hull.DepthBounds, parameters Parameters) *DepthMap {
	reference := referenceFrame.Gray
	width, height := reference.Width, reference.Height
	out := NewDepthMap(width, height)

	near, far, ok := depthBounds.Range()
	if !ok || len(neighborFrames) == 0 || parameters.NumberOfDepths < 2 {
		return out
	}

	depths := inverseDepthSamples(near, far, parameters.NumberOfDepths)
	referenceStatistics := newWindowStatistics(reference.Pixels, width, height, parameters.Window)
	homographies := make([][]matrix.Matrix3x3, len(neighborFrames))
	for n, neighbor := range neighborFrames {
		homographies[n] = planeHomographies(referenceFrame, neighbor, depths)
	}

	// scores[d][pixel]: aggregated NCC of depth d, or -1 where it could not be computed.
	scores := make([][]float32, len(depths))
	parallel.For(len(depths), func(low, high int) {
		sweep := newSweepBuffers(width, height, len(neighborFrames))

		for d := low; d < high; d++ {
			for n, neighbor := range neighborFrames {
				warp(neighbor.Gray, homographies[n][d], width, height, sweep.warped, sweep.valid)
				sweep.neighborScores[n] = neighborNCC(reference.Pixels, referenceStatistics, sweep, parameters.Window, sweep.neighborScores[n])
			}

			scores[d] = aggregate(sweep.neighborScores, parameters.TopK)
		}
	})

	selectBestDepths(out, scores, depths, depthBounds, parameters)
	return out
}
