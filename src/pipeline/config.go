package pipeline

import (
	"github.com/pheno-master/recon3d/src/filter"
	"github.com/pheno-master/recon3d/src/geometry/aabb"
	"github.com/pheno-master/recon3d/src/hull"
	"github.com/pheno-master/recon3d/src/segment"
)

type Config struct {
	ImageScale int
	VoxelSize  float64
	BBox       aabb.AABB
	Segment    segment.Parameters
	Hull       hull.Parameters
	Filter     filter.Parameters
	Fusion     string
	Stages     Stages
}
