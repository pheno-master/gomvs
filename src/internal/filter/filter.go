package filter

import (
	"github.com/pheno-master/recon3d/src/internal/camera"
	"github.com/pheno-master/recon3d/src/internal/dataset"
	"github.com/pheno-master/recon3d/src/internal/image"
	"github.com/pheno-master/recon3d/src/internal/stereo"
)

func GeometricConsistency(maps []*stereo.DepthMap, frames []*dataset.Frame, neighbors [][]int, parameters Parameters) []*stereo.DepthMap {
	return nil
}

func ApplyMask(depthMap *stereo.DepthMap, mask *image.Mask) {}

func ApplyHull(depthMap *stereo.DepthMap, camera camera.Camera, hull *image.Mask) {}
