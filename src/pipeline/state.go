package pipeline

import (
	"github.com/pheno-master/recon3d/src/cloud"
	"github.com/pheno-master/recon3d/src/dataset"
	"github.com/pheno-master/recon3d/src/hull"
	"github.com/pheno-master/recon3d/src/stereo"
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
	}, Timings{}, nil
}

func (s *State) AddFrame(frame *dataset.Frame, config Config) error {
	return nil
}
