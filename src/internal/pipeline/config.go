package pipeline

import (
	"github.com/pheno-master/recon3d/src/internal/filter"
	"github.com/pheno-master/recon3d/src/internal/geometry/aabb"
	"github.com/pheno-master/recon3d/src/internal/hull"
	"github.com/pheno-master/recon3d/src/internal/segment"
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
