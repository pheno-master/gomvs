package stereo

import (
	"math"
	"sort"

	"github.com/pheno-master/gomvs/src/dataset"
	"github.com/pheno-master/gomvs/src/geometry/matrix"
	"github.com/pheno-master/gomvs/src/hull"
	"github.com/pheno-master/gomvs/src/image"
)

// inverseDepthSamples returns count depths from near to far, evenly spaced in
// inverse depth (even steps in image disparity).
func inverseDepthSamples(near, far float32, count int) []float64 {
	inverseNear, inverseFar := 1/float64(near), 1/float64(far)
	depths := make([]float64, count)

	for i := range count {
		t := float64(i) / float64(count-1)
		depths[i] = 1 / (inverseNear + t*(inverseFar-inverseNear))
	}

	return depths
}

// planeHomographies maps reference pixels to neighbour pixels for each plane
// Z = depth in the reference camera: H = Kn (R + t nᵀ / depth) Kr⁻¹ with n = (0, 0, 1).
func planeHomographies(referenceFrame, neighbor *dataset.Frame, depths []float64) []matrix.Matrix3x3 {
	referenceToNeighbor := neighbor.Camera.WorldToCam.Multiply(referenceFrame.Camera.CamToWorld)
	rotation := referenceToNeighbor.Rotation()
	translation := referenceToNeighbor.Translation()

	kr := referenceFrame.Camera.K
	kn := neighbor.Camera.K
	neighborIntrinsic := matrix.Matrix3x3{kn.Fx, 0, kn.Cx, 0, kn.Fy, kn.Cy, 0, 0, 1}
	referenceInverse := matrix.Matrix3x3{1 / kr.Fx, 0, -kr.Cx / kr.Fx, 0, 1 / kr.Fy, -kr.Cy / kr.Fy, 0, 0, 1}

	out := make([]matrix.Matrix3x3, len(depths))
	for d, depth := range depths {
		plane := rotation
		plane[2] += translation.X / depth
		plane[5] += translation.Y / depth
		plane[8] += translation.Z / depth
		out[d] = neighborIntrinsic.Multiply(plane).Multiply(referenceInverse)
	}

	return out
}

// windowStatistics are the reference image's window sums, computed once per view.
type windowStatistics struct {
	sum            *integralImage
	sumOfSquares   *integralImage
	windowPixels   float64
	textureAllowed []bool // window has enough texture to match
}

func newWindowStatistics(values []float32, width, height, radius int) *windowStatistics {
	squares := make([]float32, len(values))
	for i, v := range values {
		squares[i] = v * v
	}

	s := &windowStatistics{
		sum:            newIntegralImage(width, height),
		sumOfSquares:   newIntegralImage(width, height),
		windowPixels:   float64((2*radius + 1) * (2*radius + 1)),
		textureAllowed: make([]bool, len(values)),
	}

	s.sum.build(values)
	s.sumOfSquares.build(squares)

	for y := radius; y < height-radius; y++ {
		for x := radius; x < width-radius; x++ {
			sum := s.sum.windowSum(x, y, radius)
			variance := s.sumOfSquares.windowSum(x, y, radius)/s.windowPixels - (sum/s.windowPixels)*(sum/s.windowPixels)
			s.textureAllowed[y*width+x] = variance > minimumReferenceDeviation*minimumReferenceDeviation
		}
	}

	return s
}

// sweepBuffers are one worker's scratch arrays.
type sweepBuffers struct {
	warped         []float32
	valid          []float32
	products       []float32
	squares        []float32
	neighborScores [][]float32
	warpedSum      *integralImage
	warpedSquares  *integralImage
	productSum     *integralImage
	validSum       *integralImage
}

func newSweepBuffers(width, height, neighbors int) *sweepBuffers {
	s := &sweepBuffers{
		warped:         make([]float32, width*height),
		valid:          make([]float32, width*height),
		products:       make([]float32, width*height),
		squares:        make([]float32, width*height),
		neighborScores: make([][]float32, neighbors),
		warpedSum:      newIntegralImage(width, height),
		warpedSquares:  newIntegralImage(width, height),
		productSum:     newIntegralImage(width, height),
		validSum:       newIntegralImage(width, height),
	}

	for n := range s.neighborScores {
		s.neighborScores[n] = make([]float32, width*height)
	}

	return s
}

// warp samples the neighbour image at H·(x, y, 1) for every pixel of a
// width x height reference view. valid is 1 where the sample lies inside the
// neighbour image, else 0 (and warped is 0 there).
func warp(neighbor *image.Gray, h matrix.Matrix3x3, width, height int, warped, valid []float32) {
	for y := range height {
		fy := float64(y)
		for x := range width {
			fx := float64(x)
			w := h[6]*fx + h[7]*fy + h[8]
			i := y*width + x

			if w <= 1e-9 {
				warped[i], valid[i] = 0, 0
				continue
			}

			value, ok := neighbor.Bilinear((h[0]*fx+h[1]*fy+h[2])/w, (h[3]*fx+h[4]*fy+h[5])/w)
			if !ok {
				warped[i], valid[i] = 0, 0
				continue
			}

			warped[i], valid[i] = value, 1
		}
	}
}

// neighborNCC computes, per reference pixel, the NCC between the reference
// window and the warped neighbour window. Pixels without a full valid window
// or without texture get -1.
func neighborNCC(reference []float32, statistics *windowStatistics, sweep *sweepBuffers, radius int, out []float32) []float32 {
	width, height := statistics.sum.width, statistics.sum.height

	for i, value := range sweep.warped {
		sweep.products[i] = value * reference[i]
		sweep.squares[i] = value * value
	}

	sweep.warpedSum.build(sweep.warped)
	sweep.warpedSquares.build(sweep.squares)
	sweep.productSum.build(sweep.products)
	sweep.validSum.build(sweep.valid)

	for i := range out {
		out[i] = -1
	}

	n := statistics.windowPixels
	for y := radius; y < height-radius; y++ {
		for x := radius; x < width-radius; x++ {
			i := y*width + x
			if !statistics.textureAllowed[i] || sweep.validSum.windowSum(x, y, radius) < n {
				continue
			}

			sumReference := statistics.sum.windowSum(x, y, radius)
			sumWarped := sweep.warpedSum.windowSum(x, y, radius)
			covariance := sweep.productSum.windowSum(x, y, radius) - sumReference*sumWarped/n
			varianceReference := statistics.sumOfSquares.windowSum(x, y, radius) - sumReference*sumReference/n
			varianceWarped := sweep.warpedSquares.windowSum(x, y, radius) - sumWarped*sumWarped/n

			denominator := varianceReference * varianceWarped
			if denominator <= 1e-12 {
				continue
			}

			out[i] = float32(covariance / math.Sqrt(denominator))
		}
	}

	return out
}

// aggregate returns, per pixel, the mean of the topK best neighbour scores
// (scores of -1 do not count). Pixels with fewer than topK valid neighbours get -1.
func aggregate(neighborScores [][]float32, topK int) []float32 {
	out := make([]float32, len(neighborScores[0]))
	best := make([]float32, 0, len(neighborScores))

	for i := range out {
		best = best[:0]
		for _, scores := range neighborScores {
			if scores[i] > -1 {
				best = append(best, scores[i])
			}
		}

		if len(best) < topK || len(best) == 0 {
			out[i] = -1
			continue
		}

		sort.Slice(best, func(a, b int) bool { return best[a] > best[b] })
		count := max(1, topK)

		var sum float32
		for _, v := range best[:count] {
			sum += v
		}

		out[i] = sum / float32(count)
	}

	return out
}

// selectBestDepths picks, per pixel, the depth with the best score within the
// pixel's depth bounds, optionally refined with a parabola in inverse depth.
func selectBestDepths(out *DepthMap, scores [][]float32, depths []float64, bounds *hull.DepthBounds, parameters Parameters) {
	for i := range out.Depth {
		if !bounds.Valid(i) {
			continue
		}

		near, far := float64(bounds.Near[i]), float64(bounds.Far[i])
		bestIndex, bestScore := -1, float32(-1)

		for d, depth := range depths {
			if depth < near || depth > far {
				continue
			}

			if scores[d][i] > bestScore {
				bestIndex, bestScore = d, scores[d][i]
			}
		}

		if bestIndex < 0 || bestScore < parameters.MinimumScore {
			continue
		}

		inverseDepth := 1 / depths[bestIndex]
		if parameters.Subpixel && bestIndex > 0 && bestIndex < len(depths)-1 {
			before, after := scores[bestIndex-1][i], scores[bestIndex+1][i]
			curvature := before - 2*bestScore + after

			if before > -1 && after > -1 && curvature < 0 {
				offset := float64(0.5 * (before - after) / curvature)
				offset = max(-0.5, min(0.5, offset))
				step := 1/depths[bestIndex+1] - 1/depths[bestIndex]
				inverseDepth += offset * step
			}
		}

		out.Depth[i] = float32(1 / inverseDepth)
		out.Score[i] = bestScore
	}
}
