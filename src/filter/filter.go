package filter

import (
	"github.com/pheno-master/recon3d/src/camera"
	"github.com/pheno-master/recon3d/src/dataset"
	"github.com/pheno-master/recon3d/src/image"
	"github.com/pheno-master/recon3d/src/stereo"
)

func GeometricConsistency(maps []*stereo.DepthMap, frames []*dataset.Frame, neighbors [][]int, parameters Parameters) []*stereo.DepthMap {
	return nil
}

func ApplyMask(depthMap *stereo.DepthMap, mask *image.Mask) {}

func ApplyHull(depthMap *stereo.DepthMap, camera camera.Camera, hull *image.Mask) {}
