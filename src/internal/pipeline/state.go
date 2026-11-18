package pipeline

import (
	"github.com/pheno-master/recon3d/src/internal/cloud"
	"github.com/pheno-master/recon3d/src/internal/dataset"
	"github.com/pheno-master/recon3d/src/internal/hull"
	"github.com/pheno-master/recon3d/src/internal/stereo"
)

type State struct {
	Dataset *dataset.Dataset
	Hull    *hull.Hull
	Depths  []*stereo.DepthMap
	Cloud   *cloud.PointCloud
}

func Run(config Config, dataset *dataset.Dataset) (*State, Timings, error) {
	return &State{
		Dataset: dataset,
	}, nil, nil
}

func (s *State) AddFrame(frame *dataset.Frame, config Config) error {
	return nil
}
