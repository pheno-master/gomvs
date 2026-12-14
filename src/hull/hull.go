package hull

import (
	"github.com/pheno-master/recon3d/src/camera"
	"github.com/pheno-master/recon3d/src/cloud"
	"github.com/pheno-master/recon3d/src/dataset"
	"github.com/pheno-master/recon3d/src/volume"
)

type Hull struct {
	Grid *volume.Grid[uint8]
	Seen *volume.Grid[uint16]
}

func NewHull(grid *volume.Grid[uint8]) *Hull {
	return &Hull{
		Grid: grid,
		Seen: volume.NewGrid[uint16](grid.GridSpecification),
	}
}

func (h *Hull) CarveFrame(frame *dataset.Frame, parameters Parameters) {}

func (h *Hull) Finalize(parameters Parameters) {}

func (h *Hull) Points() *cloud.PointCloud {
	return nil
}

func (h *Hull) RenderBounds(c camera.Camera, margin float32) *DepthBounds {
	return nil
}
