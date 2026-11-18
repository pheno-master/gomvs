package cloud

import (
	"github.com/pheno-master/recon3d/src/internal/geometry/aabb"
	"github.com/pheno-master/recon3d/src/internal/geometry/vector"
)

type PointCloud struct {
	Points  []vector.Vector
	Colors  [][3]uint8
	Normals []vector.Vector
}

func (pc *PointCloud) WritePLY(path string, binary bool) error {
	return nil
}

func (pc *PointCloud) Crop(bounds *aabb.AABB) *PointCloud {
	return nil
}

func (pc *PointCloud) VoxelDownsample(size float64) *PointCloud {
	return nil
}

func (pc *PointCloud) RemoveOutliers(k int, standardRatio float64) *PointCloud {
	return nil
}
