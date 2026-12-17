package hull

import (
	"fmt"
	"math"

	"github.com/pheno-master/gomvs/src/camera"
	"github.com/pheno-master/gomvs/src/cloud"
	"github.com/pheno-master/gomvs/src/dataset"
	"github.com/pheno-master/gomvs/src/parallel"
	"github.com/pheno-master/gomvs/src/segment"
	"github.com/pheno-master/gomvs/src/volume"
)

// Hull is a visual hull by voxel carving. Grid is 1 for voxels still occupied,
// Seen counts the views each voxel was inside of.
type Hull struct {
	Grid *volume.Grid[uint8]
	Seen *volume.Grid[uint16]
}

// NewHull starts from the given grid; voxels that are 1 are carved from there.
// Use NewFullHull to start with every voxel occupied.
func NewHull(grid *volume.Grid[uint8]) *Hull {
	return &Hull{
		Grid: grid,
		Seen: volume.NewGrid[uint16](grid.GridSpecification),
	}
}

// NewFullHull is a hull over the whole grid with every voxel occupied.
func NewFullHull(spec volume.GridSpecification) *Hull {
	grid := volume.NewGrid[uint8](spec)
	grid.Fill(1)

	return NewHull(grid)
}

// CarveFrame removes every occupied voxel whose centre projects onto the
// background of the frame's mask (frame.Mask, from a mask file or from
// segmentation). Voxels outside the view are only carved with
// CarveOutsideFieldOfView.
func (h *Hull) CarveFrame(frame *dataset.Frame, parameters Parameters) error {
	mask := frame.Mask
	if mask == nil {
		return fmt.Errorf("frame %d: no mask to carve with", frame.ID)
	}

	if parameters.MaskDilate > 0 {
		mask = segment.Dilate(mask, parameters.MaskDilate)
	}

	spec := h.Grid.GridSpecification
	c := frame.Camera

	parallel.For(spec.NZ, func(low, high int) {
		for k := low; k < high; k++ {
			for j := range spec.NY {
				for i := range spec.NX {
					index := spec.Index(i, j, k)
					if h.Grid.Data[index] == 0 {
						continue
					}

					u, v, _, ok := c.Project(spec.Center(i, j, k))
					if !ok {
						if parameters.CarveOutsideFieldOfView {
							h.Grid.Data[index] = 0
						}

						continue
					}

					h.Seen.Data[index]++
					if !mask.At(int(math.Round(u)), int(math.Round(v))) {
						h.Grid.Data[index] = 0
					}
				}
			}
		}
	})

	return nil
}

// Finalize removes voxels seen by fewer than MinimumViews views: nothing has
// constrained them.
func (h *Hull) Finalize(parameters Parameters) {
	for i, seen := range h.Seen.Data {
		if int(seen) < parameters.MinimumViews {
			h.Grid.Data[i] = 0
		}
	}
}

// OccupiedCount is the number of occupied voxels.
func (h *Hull) OccupiedCount() int {
	count := 0
	for _, v := range h.Grid.Data {
		if v != 0 {
			count++
		}
	}

	return count
}

// Points returns the centres of all occupied voxels.
func (h *Hull) Points() *cloud.PointCloud {
	spec := h.Grid.GridSpecification
	out := &cloud.PointCloud{}

	for index, v := range h.Grid.Data {
		if v == 0 {
			continue
		}

		out.Points = append(out.Points, spec.Center(spec.Coordinates(index)))
	}

	return out
}

// RenderBounds projects every occupied voxel into the camera and returns, per
// pixel, the nearest and farthest voxel depth, widened by margin (metres).
// Pixels no voxel projects to get no range.
func (h *Hull) RenderBounds(c camera.Camera, margin float32) *DepthBounds {
	spec := h.Grid.GridSpecification
	width, height := c.K.Width, c.K.Height
	bounds := NewDepthBounds(width, height)
	for i := range bounds.Near {
		bounds.Near[i] = float32(math.Inf(1))
	}

	for index, v := range h.Grid.Data {
		if v == 0 {
			continue
		}

		centre := spec.Center(spec.Coordinates(index))
		u, v, depth, ok := c.Project(centre)
		if !ok {
			continue
		}

		// Half the voxel's diagonal, projected, gives its footprint in pixels.
		radius := int(math.Ceil(c.K.Fx * spec.VoxelSize * math.Sqrt(3) / 2 / depth))
		near := float32(depth-spec.VoxelSize) - margin
		far := float32(depth+spec.VoxelSize) + margin
		x0, y0 := int(math.Round(u)), int(math.Round(v))

		for y := max(0, y0-radius); y <= min(height-1, y0+radius); y++ {
			for x := max(0, x0-radius); x <= min(width-1, x0+radius); x++ {
				i := y*width + x
				bounds.Near[i] = min(bounds.Near[i], max(near, 0.01))
				bounds.Far[i] = max(bounds.Far[i], far)
			}
		}
	}

	for i := range bounds.Near {
		if bounds.Far[i] == 0 {
			bounds.Near[i] = 0
		}
	}

	return bounds
}
