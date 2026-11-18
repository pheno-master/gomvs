package stereo

import "github.com/pheno-master/recon3d/src/internal/image"

type referencePatch struct {
	Values                   []float32
	Mean                     float32
	InverseStandardDeviation float32
}

func extractReferencePatch(gray *image.Gray, x, y, r int) (referencePatch, bool) {
	return referencePatch{}, false
}

func samplePatch(destination []float32, gray *image.Gray, SOMETHING_ELSE int) bool {
	return false
}

func ncc(a referencePatch, b []float32) float32 {
	return 0.0
}
