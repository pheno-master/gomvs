package camera

import (
	"log"

	"github.com/pheno-master/recon3d/src/internal/geometry/matrix"
	"github.com/pheno-master/recon3d/src/internal/geometry/vector"
)

type Camera struct {
	Intrinsics    Intrinsics    `json:"intrinsics"`
	CameraToWorld matrix.Matrix `json:"camera_to_world"`
	WorldToCamera matrix.Matrix `json:"world_to_camera"`
	Center        vector.Vector `json:"center"`
}

func NewCamera(intrinsics Intrinsics, cameraToWorld matrix.Matrix) Camera {
	worldToCamera, ok := cameraToWorld.Inverse()
	if !ok {
		log.Fatal("Failed to invert cameraToWorld matrix")
	}

	return Camera{
		Intrinsics:    intrinsics,
		CameraToWorld: cameraToWorld,
		WorldToCamera: worldToCamera,
		Center:        cameraToWorld.Translation(),
	}
}

func (c Camera) Project(point vector.Vector) (u, v, depth float64, ok bool) {
	return 0, 0, 0, false
}

func (c Camera) Unproject(u, v, depth float64) vector.Vector {
	return nil
}

func (c Camera) ViewDirection() vector.Vector {
	return nil
}
