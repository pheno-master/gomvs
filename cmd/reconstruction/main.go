// Command reconstruction builds a 3D point cloud of the plant from one scan:
// plane-sweep depth maps between neighbouring views, filtered by geometric
// consistency and fused into one cloud, optionally with a visual hull.
//
// Usage:
//
//	reconstruction -data scan_dir [-out dir] [-intrinsics intrinsics_calibrated.json] [-poses poses_refined.json]
//	               [-scale 2] [-voxel 0.002] [-depths 96] [-neighbors 4] [-window 4] [-score 0.6]
//	               [-fusion points|tsdf] [-segment excess_green|none] [-hull] [-hull-bounds] [-mask-depths]
//	               [-bbox minx,miny,minz,maxx,maxy,maxz] [-save-depths]
//
// Without -bbox, the plant box is the plant cylinder of the scan's metadata.json.
// Writes cloud.ply (and hull.ply, depth/*.png, mask/*.png when asked) to the output folder.
package main

import (
	"flag"
	"fmt"
	"log"
	"os"
	"path/filepath"

	"github.com/pheno-master/gomvs/src/dataset"
	"github.com/pheno-master/gomvs/src/geometry/aabb"
	"github.com/pheno-master/gomvs/src/image"
	"github.com/pheno-master/gomvs/src/pipeline"
)

func main() {
	config := pipeline.DefaultConfig()

	data := flag.String("data", "", "scan folder (required)")
	out := flag.String("out", "", "output folder (default: <data>/reconstruction)")
	intrinsicsFile := flag.String("intrinsics", "intrinsics_calibrated.json", "intrinsics file in the scan folder")
	posesFile := flag.String("poses", "poses_refined.json", "poses file in the scan folder")
	bboxString := flag.String("bbox", "", "plant box in metres: minx,miny,minz,maxx,maxy,maxz")
	flag.IntVar(&config.ImageScale, "scale", config.ImageScale, "image downsampling factor (power of two)")
	flag.Float64Var(&config.VoxelSize, "voxel", config.VoxelSize, "voxel size and final point spacing in metres")
	minimumDepth := flag.Float64("min-depth", float64(config.MinimumDepth), "nearest depth searched, in metres")
	flag.IntVar(&config.Stereo.NumberOfDepths, "depths", config.Stereo.NumberOfDepths, "depth hypotheses per pixel")
	flag.IntVar(&config.Stereo.NumberOfNeighbors, "neighbors", config.Stereo.NumberOfNeighbors, "neighbour views per view")
	flag.IntVar(&config.Stereo.Window, "window", config.Stereo.Window, "NCC window radius in pixels")
	score := flag.Float64("score", float64(config.Stereo.MinimumScore), "minimum NCC score")
	flag.StringVar(&config.Fusion, "fusion", config.Fusion, "fusion: points or tsdf")
	segmentMethod := flag.String("segment", config.Segment.Method, "segmentation: excess_green, hsv or none")
	flag.BoolVar(&config.Stages.Hull, "hull", config.Stages.Hull, "carve a visual hull from the masks")
	flag.BoolVar(&config.Stages.HullBounds, "hull-bounds", config.Stages.HullBounds, "search depths only inside the hull")
	flag.BoolVar(&config.Stages.MaskDepths, "mask-depths", config.Stages.MaskDepths, "remove depths outside the plant masks")
	flag.BoolVar(&config.Stages.Consistency, "consistency", config.Stages.Consistency, "geometric consistency filter")
	saveDepths := flag.Bool("save-depths", false, "write depth maps and masks as PNG")
	flag.Parse()

	if *data == "" {
		flag.Usage()
		os.Exit(2)
	}

	config.Stereo.MinimumScore = float32(*score)
	config.MinimumDepth = float32(*minimumDepth)
	config.Segment.Method = *segmentMethod
	if *segmentMethod == "none" {
		config.Segment.Method = ""
	}

	if config.Stages.HullBounds {
		config.Stages.Hull = true
	}

	if *bboxString != "" {
		box, err := aabb.Parse(*bboxString)
		if err != nil {
			log.Fatal(err)
		}

		config.BBox = box
	}

	ds, err := dataset.LoadFrom(*data, dataset.SourceFiles{IntrinsicsFile: *intrinsicsFile, PosesFile: *posesFile})
	if err != nil {
		log.Fatal(err)
	}

	fmt.Printf("loaded %d frames from %s (%s, %s)\n", len(ds.Frames), ds.Root, *intrinsicsFile, *posesFile)

	state, timings, err := pipeline.Run(config, ds)
	if err != nil {
		log.Fatal(err)
	}

	if *out == "" {
		*out = filepath.Join(ds.Root, "reconstruction")
	}

	if err := os.MkdirAll(*out, 0o755); err != nil {
		log.Fatal(err)
	}

	report(state)
	if err := write(state, *out, *saveDepths); err != nil {
		log.Fatal(err)
	}

	fmt.Printf("timings:\n%s", timings)
}

// report prints what each stage produced.
func report(state *pipeline.State) {
	b := state.Box
	fmt.Printf("plant box: (%.3f, %.3f, %.3f) .. (%.3f, %.3f, %.3f) m\n",
		b.Minimum.X, b.Minimum.Y, b.Minimum.Z, b.Maximum.X, b.Maximum.Y, b.Maximum.Z)

	if state.Hull != nil {
		fmt.Printf("hull: %d occupied voxels\n", state.Hull.OccupiedCount())
	}

	if state.RawDepths != nil {
		raw, kept := 0, 0
		for i := range state.RawDepths {
			raw += state.RawDepths[i].ValidCount()
			kept += state.Depths[i].ValidCount()
		}

		fmt.Printf("depths: %d from the plane sweep, %d after filtering (%.0f%%)\n", raw, kept, 100*float64(kept)/float64(max(1, raw)))
	}

	cloudBounds := state.Cloud.Bounds()
	size := cloudBounds.Size()
	fmt.Printf("cloud: %d points, extent %.0f x %.0f x %.0f mm\n", state.Cloud.Len(), 1000*size.X, 1000*size.Y, 1000*size.Z)
}

func write(state *pipeline.State, out string, saveDepths bool) error {
	cloudPath := filepath.Join(out, "cloud.ply")
	if err := state.Cloud.WritePLY(cloudPath, true); err != nil {
		return err
	}

	fmt.Printf("wrote %s\n", cloudPath)

	if state.Hull != nil {
		if err := state.Hull.Points().WritePLY(filepath.Join(out, "hull.ply"), true); err != nil {
			return err
		}
	}

	if !saveDepths {
		return nil
	}

	for _, folder := range []string{"depth", "depth_raw", "mask"} {
		if err := os.MkdirAll(filepath.Join(out, folder), 0o755); err != nil {
			return err
		}
	}

	for i, frame := range state.Dataset.Frames {
		name := fmt.Sprintf("%06d.png", frame.ID)

		if state.Depths != nil {
			near, far, ok := state.Bounds[i].Range()
			if ok {
				depthMap, raw := state.Depths[i], state.RawDepths[i]
				if err := image.SaveDepthPNG(filepath.Join(out, "depth", name), depthMap.Depth, depthMap.Width, depthMap.Height, near, far); err != nil {
					return err
				}

				if err := image.SaveDepthPNG(filepath.Join(out, "depth_raw", name), raw.Depth, raw.Width, raw.Height, near, far); err != nil {
					return err
				}
			}
		}

		if frame.Mask != nil {
			if err := frame.Mask.SavePNG(filepath.Join(out, "mask", name)); err != nil {
				return err
			}
		}
	}

	return nil
}
