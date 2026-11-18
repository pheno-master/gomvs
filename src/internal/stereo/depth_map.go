package stereo

import (
	"github.com/pheno-master/recon3d/src/internal/dataset"
	"github.com/pheno-master/recon3d/src/internal/hull"
)

type DepthMap struct {
	Width  int
	Height int
	Depth  []float32
	Score  []float32
}

func SelectNeighbors(frames []*dataset.Frame, reference int, parameters Parameters) []int {
	return nil
}

func PlaneSweep(referenceFrame *dataset.Frame, neighborFrames []*dataset.Frame, depthBounds *hull.DepthBounds, parameters Parameters) *DepthMap {
	return nil
}
