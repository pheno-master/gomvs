package pipeline

import (
	"errors"
	"fmt"

	"github.com/pheno-master/gomvs/src/cloud"
	"github.com/pheno-master/gomvs/src/dataset"
	"github.com/pheno-master/gomvs/src/filter"
	"github.com/pheno-master/gomvs/src/fusion"
	"github.com/pheno-master/gomvs/src/geometry/aabb"
	"github.com/pheno-master/gomvs/src/hull"
	"github.com/pheno-master/gomvs/src/parallel"
	"github.com/pheno-master/gomvs/src/segment"
	"github.com/pheno-master/gomvs/src/stereo"
	"github.com/pheno-master/gomvs/src/volume"
)

// State is everything the pipeline produced for one scan.
type State struct {
	Dataset   *dataset.Dataset
	Box       aabb.AABB
	Hull      *hull.Hull
	Neighbors [][]int
	Bounds    []*hull.DepthBounds
	RawDepths []*stereo.DepthMap // straight from the plane sweep
	Depths    []*stereo.DepthMap // after filtering
	Cloud     *cloud.PointCloud
}

// Run reconstructs the plant of one scan: images, optional segmentation and
// visual hull, plane-sweep depth maps, filtering, fusion and cloud clean-up.
func Run(config Config, dataset *dataset.Dataset) (*State, Timings, error) {
	timings := Timings{}
	state := &State{Dataset: dataset}

	err := timings.measure("images", func() error {
		return dataset.LoadImages(datasetLoadOptions(config))
	})

	if err != nil {
		return nil, timings, err
	}

	if state.Box, err = plantBox(config, dataset); err != nil {
		return nil, timings, err
	}

	steps := []struct {
		name    string
		enabled bool
		run     func(Config) error
	}{
		{"segment", config.Segment.Method != "", state.segment},
		{"hull", config.Stages.Hull, state.carveHull},
		{"stereo", config.Stages.Stereo, state.computeDepths},
		{"consistency", config.Stages.Stereo && config.Stages.Consistency, state.filterDepths},
		{"fusion", true, state.fuse},
		{"cloud", true, state.cleanCloud},
	}

	for _, step := range steps {
		if !step.enabled {
			continue
		}

		if err := timings.measure(step.name, func() error { return step.run(config) }); err != nil {
			return state, timings, fmt.Errorf("%s: %w", step.name, err)
		}
	}

	return state, timings, nil
}

func datasetLoadOptions(config Config) dataset.LoadOptions {
	return dataset.LoadOptions{Scale: config.ImageScale, KeepColor: true, LoadMasks: true}
}

// plantBox is the configured box, or the plant cylinder of the scan's metadata.json.
func plantBox(config Config, d *dataset.Dataset) (aabb.AABB, error) {
	if config.BBox.Valid() && config.BBox.Size().Norm() > 0 {
		return config.BBox, nil
	}

	box, ok, err := d.PlantBox()
	if err != nil {
		return aabb.AABB{}, err
	}

	if !ok {
		return aabb.AABB{}, errors.New("no box: set Config.BBox or give the scan a metadata.json with the plant cylinder")
	}

	return box, nil
}

// segment gives every frame a plant mask (replacing masks loaded from files).
func (s *State) segment(config Config) error {
	errs := make([]error, len(s.Dataset.Frames))

	parallel.For(len(s.Dataset.Frames), func(low, high int) {
		for i := low; i < high; i++ {
			frame := s.Dataset.Frames[i]
			frame.Mask, errs[i] = segment.Segment(frame, config.Segment)
		}
	})

	return errors.Join(errs...)
}

// AddFrame carves one frame into the hull, creating the hull over the plant box
// on the first call. The frame needs a mask. This is the step an active scan
// repeats after every new view.
func (s *State) AddFrame(frame *dataset.Frame, config Config) error {
	if s.Hull == nil {
		s.Hull = hull.NewFullHull(volume.SpecificationFromAABB(s.Box, config.VoxelSize))
	}

	return s.Hull.CarveFrame(frame, config.Hull)
}

func (s *State) carveHull(config Config) error {
	for _, frame := range s.Dataset.Frames {
		if err := s.AddFrame(frame, config); err != nil {
			return err
		}
	}

	s.Hull.Finalize(config.Hull)
	if s.Hull.OccupiedCount() == 0 {
		return errors.New("every voxel was carved away (masks or poses wrong?)")
	}

	return nil
}

// computeDepths runs the plane sweep for every frame against its neighbours.
func (s *State) computeDepths(config Config) error {
	frames := s.Dataset.Frames
	s.Neighbors = make([][]int, len(frames))
	s.Bounds = make([]*hull.DepthBounds, len(frames))
	s.RawDepths = make([]*stereo.DepthMap, len(frames))

	for r, frame := range frames {
		s.Neighbors[r] = stereo.SelectNeighbors(frames, r, config.Stereo)
		if config.Stages.HullBounds && s.Hull != nil {
			s.Bounds[r] = s.Hull.RenderBounds(frame.Camera, config.DepthMargin)
		} else {
			s.Bounds[r] = hull.BoxBounds(frame.Camera, s.Box, config.DepthMargin, config.MinimumDepth)
		}

		neighborFrames := make([]*dataset.Frame, len(s.Neighbors[r]))
		for n, index := range s.Neighbors[r] {
			neighborFrames[n] = frames[index]
		}

		depthMap := stereo.PlaneSweep(frame, neighborFrames, s.Bounds[r], config.Stereo)
		filter.ApplyDepthBounds(depthMap, s.Bounds[r])
		if config.Stages.MaskDepths && frame.Mask != nil {
			filter.ApplyMask(depthMap, frame.Mask)
		}

		s.RawDepths[r] = depthMap
	}

	s.Depths = s.RawDepths
	return nil
}

func (s *State) filterDepths(config Config) error {
	s.Depths = filter.GeometricConsistency(s.RawDepths, s.Dataset.Frames, s.Neighbors, config.Filter)
	return nil
}

// fuse turns the depth maps (or, without stereo, the hull) into one cloud.
func (s *State) fuse(config Config) error {
	switch {
	case !config.Stages.Stereo && s.Hull != nil:
		s.Cloud = s.Hull.Points()
	case !config.Stages.Stereo:
		return errors.New("nothing to fuse: enable Stereo or Hull")
	case config.Fusion == FusionTSDF:
		tsdf := fusion.NewTSDF(volume.SpecificationFromAABB(s.Box, config.VoxelSize), config.Cloud.TruncationDistance)
		for i, depthMap := range s.Depths {
			tsdf.Integrate(depthMap, s.Dataset.Frames[i])
		}

		s.Cloud = tsdf.ExtractPoints(config.Cloud.MinimumTSDFWeight)
	case config.Fusion == FusionPoints || config.Fusion == "":
		s.Cloud = fusion.FusePoints(s.Depths, s.Dataset.Frames)
	default:
		return fmt.Errorf("unknown fusion method %q", config.Fusion)
	}

	return nil
}

// cleanCloud crops to the plant box, thins to one point per voxel and removes outliers.
func (s *State) cleanCloud(config Config) error {
	s.Cloud = s.Cloud.Crop(&s.Box)
	if config.VoxelSize > 0 {
		s.Cloud = s.Cloud.VoxelDownsample(config.VoxelSize)
	}

	if config.Cloud.OutlierNeighbors > 0 {
		s.Cloud = s.Cloud.RemoveOutliers(config.Cloud.OutlierNeighbors, config.Cloud.OutlierStandardRatio)
	}

	return nil
}
