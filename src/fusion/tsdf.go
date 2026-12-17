package fusion

import (
	"math"

	"github.com/pheno-master/gomvs/src/cloud"
	"github.com/pheno-master/gomvs/src/dataset"
	"github.com/pheno-master/gomvs/src/parallel"
	"github.com/pheno-master/gomvs/src/stereo"
	"github.com/pheno-master/gomvs/src/volume"
)

// TSDF is a truncated signed distance volume: each voxel holds the weighted
// mean distance to the nearest observed surface along the viewing rays,
// divided by Truncation and clamped to [-1, 1]; positive in front of the surface.
type TSDF struct {
	Distance   *volume.Grid[float32]
	Weight     *volume.Grid[float32]
	Truncation float64
}

func NewTSDF(gridSpecification volume.GridSpecification, truncation float64) *TSDF {
	return &TSDF{
		Distance:   volume.NewGrid[float32](gridSpecification),
		Weight:     volume.NewGrid[float32](gridSpecification),
		Truncation: truncation,
	}
}

// Integrate adds one depth map: every voxel that projects onto a pixel with a
// depth, and is not more than Truncation behind that surface, is updated.
func (t *TSDF) Integrate(depthMap *stereo.DepthMap, frame *dataset.Frame) {
	spec := t.Distance.GridSpecification
	c := frame.Camera

	parallel.For(spec.NZ, func(low, high int) {
		for k := low; k < high; k++ {
			for j := range spec.NY {
				for i := range spec.NX {
					u, v, voxelDepth, ok := c.Project(spec.Center(i, j, k))
					if !ok {
						continue
					}

					x, y := int(math.Round(u)), int(math.Round(v))
					if x < 0 || y < 0 || x >= depthMap.Width || y >= depthMap.Height {
						continue
					}

					surfaceDepth := float64(depthMap.Depth[y*depthMap.Width+x])
					if surfaceDepth <= 0 {
						continue
					}

					distance := surfaceDepth - voxelDepth
					if distance < -t.Truncation {
						continue // hidden behind the surface
					}

					value := float32(min(1, distance/t.Truncation))
					index := spec.Index(i, j, k)
					weight := t.Weight.Data[index]
					t.Distance.Data[index] = (t.Distance.Data[index]*weight + value) / (weight + 1)
					t.Weight.Data[index] = weight + 1
				}
			}
		}
	})
}

// ExtractPoints returns the surface: one point per sign change between
// neighbouring voxels (along x, y and z), both observed at least minimumWeight
// times, placed at the linear zero crossing.
func (t *TSDF) ExtractPoints(minimumWeight float32) *cloud.PointCloud {
	spec := t.Distance.GridSpecification
	out := &cloud.PointCloud{}
	steps := [3][3]int{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}

	for k := range spec.NZ {
		for j := range spec.NY {
			for i := range spec.NX {
				index := spec.Index(i, j, k)
				if t.Weight.Data[index] < minimumWeight {
					continue
				}

				value := t.Distance.Data[index]
				for _, step := range steps {
					ni, nj, nk := i+step[0], j+step[1], k+step[2]
					if ni >= spec.NX || nj >= spec.NY || nk >= spec.NZ {
						continue
					}

					neighbor := spec.Index(ni, nj, nk)
					neighborValue := t.Distance.Data[neighbor]
					if t.Weight.Data[neighbor] < minimumWeight || (value > 0) == (neighborValue > 0) {
						continue
					}

					// Truncated values (|v| = 1) are not distances: skip those crossings.
					if math.Abs(float64(value)) >= 1 || math.Abs(float64(neighborValue)) >= 1 {
						continue
					}

					fraction := float64(value / (value - neighborValue))
					a, b := spec.Center(i, j, k), spec.Center(ni, nj, nk)
					out.Points = append(out.Points, a.Add(b.Subtract(a).Scale(fraction)))
				}
			}
		}
	}

	return out
}
