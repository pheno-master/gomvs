package pipeline

import (
	"github.com/pheno-master/gomvs/src/filter"
	"github.com/pheno-master/gomvs/src/geometry/aabb"
	"github.com/pheno-master/gomvs/src/hull"
	"github.com/pheno-master/gomvs/src/segment"
	"github.com/pheno-master/gomvs/src/stereo"
)

// Fusion methods.
const (
	FusionPoints = "points" // every filtered depth becomes a point
	FusionTSDF   = "tsdf"   // depths are averaged in a signed distance volume
)

type Config struct {
	ImageScale   int       // 1, 2, 4: images are downsampled by this factor
	VoxelSize    float64   // metres: hull and TSDF voxels, and the final cloud's spacing
	BBox         aabb.AABB // region of the plant; empty: the plant cylinder of metadata.json
	DepthMargin  float32   // metres added to each depth bound
	MinimumDepth float32   // metres: nothing is nearer to a camera than this
	Segment      segment.Parameters
	Hull         hull.Parameters
	Stereo       stereo.Parameters
	Filter       filter.Parameters
	Cloud        CloudParameters
	Fusion       string // FusionPoints or FusionTSDF
	Stages       Stages
}

// CloudParameters clean the fused cloud.
type CloudParameters struct {
	OutlierNeighbors     int     // statistical outlier removal: neighbours per point (0: off)
	OutlierStandardRatio float64 // and standard deviations above the mean distance
	TruncationDistance   float64 // TSDF truncation (metres)
	MinimumTSDFWeight    float32 // TSDF voxels need this many observations
}

// DefaultConfig is tuned for the JetCobot scans (640x480 images, plant about
// 0.4 m from the camera, views about 17 to 25 degrees apart).
func DefaultConfig() Config {
	return Config{
		ImageScale:   2,
		VoxelSize:    0.002,
		DepthMargin:  0.01,
		MinimumDepth: 0.15,
		Segment: segment.Parameters{
			Method:           segment.MethodExcessGreen,
			OpenRadius:       2,
			CloseRadius:      4,
			MinimumComponent: 200,
		},
		Hull: hull.Parameters{
			MaskDilate:              4,
			MinimumViews:            3,
			CarveOutsideFieldOfView: false,
		},
		Stereo: stereo.Parameters{
			NumberOfNeighbors:   4,
			MinimumAngleDegrees: 5,
			MaximumAngleDegrees: 40,
			NumberOfDepths:      96,
			Window:              4,
			TopK:                2,
			MinimumScore:        0.6,
			Subpixel:            true,
		},
		Filter: filter.Parameters{
			MaximumRelativeDepthError: 0.01,
			MaximumReprojectionPixels: 1.5,
			MinimumAgreeingViews:      2,
		},
		Cloud: CloudParameters{
			OutlierNeighbors:     16,
			OutlierStandardRatio: 2.0,
			TruncationDistance:   0.006,
			MinimumTSDFWeight:    2,
		},
		Fusion: FusionPoints,
		Stages: Stages{
			Hull:        false,
			Stereo:      true,
			HullBounds:  false,
			Consistency: true,
			MaskDepths:  false,
		},
	}
}
