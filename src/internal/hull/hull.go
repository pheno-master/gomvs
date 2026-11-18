package hull

import (
	"github.com/pheno-master/recon3d/src/internal/camera"
	"github.com/pheno-master/recon3d/src/internal/cloud"
	"github.com/pheno-master/recon3d/src/internal/dataset"
	"github.com/pheno-master/recon3d/src/internal/volume"
)

type Hull struct {
	Grid *volume.Grid[uint8]
	Seen *volume.Grid[uint16]
}

func NewHull(grid *volume.Grid[uint8]) *Hull {
	return &Hull{}
}

func (h *Hull) CarveFrame(frame *dataset.Frame, parameters Parameters) {}

func (h *Hull) Finalize(parameters Parameters) {}

func (h *Hull) Points() *cloud.PointCloud {
	return nil
}

func (h *Hull) RenderBounds(c camera.Camera, margin float32) *DepthBounds {
	return nil
}
