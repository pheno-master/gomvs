package cloud

import (
	"github.com/pheno-master/recon3d/src/geometry/aabb"
	"github.com/pheno-master/recon3d/src/geometry/vector"
)

type PointCloud struct {
	Points  []vector.Vector3D
	Colors  [][3]uint8
	Normals []vector.Vector3D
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
