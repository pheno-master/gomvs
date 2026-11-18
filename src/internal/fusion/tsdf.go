package fusion

import (
	"github.com/pheno-master/recon3d/src/internal/cloud"
	"github.com/pheno-master/recon3d/src/internal/dataset"
	"github.com/pheno-master/recon3d/src/internal/stereo"
	"github.com/pheno-master/recon3d/src/internal/volume"
)

type TSDF struct {
	Distance   *volume.Grid[float32]
	Weight     *volume.Grid[float32]
	Truncation float64
}

func NewTSDF(gridSpecification volume.GridSpecification, truncation float64) *TSDF {
	return &TSDF{
		Distance:   volume.NewGrid[float32](gridSpecification),
		Weight:     volume.NewGrid[float32](gridSpecification),
		Truncation: truncation,
	}
}

func (t *TSDF) Integrate(depthMap *stereo.DepthMap, frame *dataset.Frame) {}

func (t *TSDF) ExtractPoints(minimumWeight float32) *cloud.PointCloud {
	return nil
}
