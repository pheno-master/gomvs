package dataset

import "github.com/pheno-master/recon3d/src/internal/camera"

type Dataset struct {
	Root       string
	Intrinsics camera.Intrinsics
	Frames     []*Frame
}

func Load(root string) (*Dataset, error) {
	return nil, nil
}

func (d *Dataset) LoadImages(scale int) error {
	return nil
}

func (d *Dataset) Subset(ids []int) *Dataset {
	return nil
}
