package cloud

import (
	"bufio"
	"encoding/binary"
	"fmt"
	"math"
	"os"

	"github.com/pheno-master/gomvs/src/geometry/aabb"
	"github.com/pheno-master/gomvs/src/geometry/vector"
	"github.com/pheno-master/gomvs/src/parallel"
	"github.com/pheno-master/gomvs/src/spatial"
)

// PointCloud is a list of points with optional per-point colours and normals.
// Colors and Normals are either empty or as long as Points.
type PointCloud struct {
	Points  []vector.Vector3D
	Colors  [][3]uint8
	Normals []vector.Vector3D
}

// Len is the number of points.
func (pc *PointCloud) Len() int {
	return len(pc.Points)
}

func (pc *PointCloud) hasColors() bool {
	return len(pc.Colors) == len(pc.Points) && len(pc.Points) > 0
}

func (pc *PointCloud) hasNormals() bool {
	return len(pc.Normals) == len(pc.Points) && len(pc.Points) > 0
}

// Append adds the points of other (colours and normals only if both clouds have them).
func (pc *PointCloud) Append(other *PointCloud) {
	keepColors := (pc.Len() == 0 || pc.hasColors()) && other.hasColors()
	keepNormals := (pc.Len() == 0 || pc.hasNormals()) && other.hasNormals()

	pc.Points = append(pc.Points, other.Points...)
	if keepColors {
		pc.Colors = append(pc.Colors, other.Colors...)
	} else {
		pc.Colors = nil
	}

	if keepNormals {
		pc.Normals = append(pc.Normals, other.Normals...)
	} else {
		pc.Normals = nil
	}
}

// Bounds is the smallest box around all points.
func (pc *PointCloud) Bounds() aabb.AABB {
	b := aabb.EmptyAABB()
	for _, p := range pc.Points {
		b = b.Extend(p)
	}

	return b
}

// WritePLY writes the cloud as a PLY file (binary little-endian or ASCII), with
// x y z as float, colours as uchar red green blue and normals as float nx ny nz.
func (pc *PointCloud) WritePLY(path string, binaryFormat bool) error {
	f, err := os.Create(path)
	if err != nil {
		return err
	}

	w := bufio.NewWriter(f)
	format := "ascii"
	if binaryFormat {
		format = "binary_little_endian"
	}

	fmt.Fprintf(w, "ply\nformat %s 1.0\nelement vertex %d\n", format, pc.Len())
	fmt.Fprint(w, "property float x\nproperty float y\nproperty float z\n")

	if pc.hasNormals() {
		fmt.Fprint(w, "property float nx\nproperty float ny\nproperty float nz\n")
	}

	if pc.hasColors() {
		fmt.Fprint(w, "property uchar red\nproperty uchar green\nproperty uchar blue\n")
	}

	fmt.Fprint(w, "end_header\n")

	for i, p := range pc.Points {
		values := []float32{float32(p.X), float32(p.Y), float32(p.Z)}
		if pc.hasNormals() {
			n := pc.Normals[i]
			values = append(values, float32(n.X), float32(n.Y), float32(n.Z))
		}

		if binaryFormat {
			for _, v := range values {
				binary.Write(w, binary.LittleEndian, v)
			}

			if pc.hasColors() {
				w.Write(pc.Colors[i][:])
			}

			continue
		}

		for j, v := range values {
			if j > 0 {
				w.WriteByte(' ')
			}

			fmt.Fprintf(w, "%g", v)
		}

		if pc.hasColors() {
			c := pc.Colors[i]
			fmt.Fprintf(w, " %d %d %d", c[0], c[1], c[2])
		}

		w.WriteByte('\n')
	}

	if err := w.Flush(); err != nil {
		f.Close()
		return err
	}

	return f.Close()
}

// subset returns the points at the given indices, with their colours and normals.
func (pc *PointCloud) subset(indices []int) *PointCloud {
	out := &PointCloud{Points: make([]vector.Vector3D, len(indices))}
	if pc.hasColors() {
		out.Colors = make([][3]uint8, len(indices))
	}

	if pc.hasNormals() {
		out.Normals = make([]vector.Vector3D, len(indices))
	}

	for j, i := range indices {
		out.Points[j] = pc.Points[i]
		if out.Colors != nil {
			out.Colors[j] = pc.Colors[i]
		}

		if out.Normals != nil {
			out.Normals[j] = pc.Normals[i]
		}
	}

	return out
}

// Crop keeps the points inside bounds (borders included).
func (pc *PointCloud) Crop(bounds *aabb.AABB) *PointCloud {
	var keep []int
	for i, p := range pc.Points {
		if bounds.Contains(p) {
			keep = append(keep, i)
		}
	}

	return pc.subset(keep)
}

type voxelKey [3]int64

type voxelSum struct {
	position vector.Vector3D
	normal   vector.Vector3D
	color    [3]float64
	count    float64
}

// VoxelDownsample replaces all points in each voxel of the given size by their
// mean (position, colour and normal), in order of first appearance.
func (pc *PointCloud) VoxelDownsample(size float64) *PointCloud {
	sums := map[voxelKey]*voxelSum{}
	var order []voxelKey

	for i, p := range pc.Points {
		key := voxelKey{
			int64(math.Floor(p.X / size)),
			int64(math.Floor(p.Y / size)),
			int64(math.Floor(p.Z / size)),
		}

		s, ok := sums[key]
		if !ok {
			s = &voxelSum{}
			sums[key] = s
			order = append(order, key)
		}

		s.position = s.position.Add(p)
		s.count++

		if pc.hasNormals() {
			s.normal = s.normal.Add(pc.Normals[i])
		}

		if pc.hasColors() {
			for c := range 3 {
				s.color[c] += float64(pc.Colors[i][c])
			}
		}
	}

	out := &PointCloud{Points: make([]vector.Vector3D, len(order))}
	if pc.hasColors() {
		out.Colors = make([][3]uint8, len(order))
	}

	if pc.hasNormals() {
		out.Normals = make([]vector.Vector3D, len(order))
	}

	for j, key := range order {
		s := sums[key]
		out.Points[j] = s.position.Scale(1 / s.count)

		if out.Normals != nil {
			out.Normals[j] = s.normal.Normalize()
		}

		if out.Colors != nil {
			for c := range 3 {
				out.Colors[j][c] = uint8(math.Round(s.color[c] / s.count))
			}
		}
	}

	return out
}

// RemoveOutliers is statistical outlier removal: for every point the mean
// distance to its k nearest neighbours is computed, and points whose mean
// distance is above the global mean + standardRatio * standard deviation are removed.
func (pc *PointCloud) RemoveOutliers(k int, standardRatio float64) *PointCloud {
	if pc.Len() <= k {
		return pc.subset(nil)
	}

	meanDistances := pc.meanNeighbourDistances(k)

	var sum, sumSquares float64
	for _, d := range meanDistances {
		sum += d
		sumSquares += d * d
	}

	n := float64(len(meanDistances))
	mean := sum / n
	standardDeviation := math.Sqrt(max(0, sumSquares/n-mean*mean))
	limit := mean + standardRatio*standardDeviation

	var keep []int
	for i, d := range meanDistances {
		if d <= limit {
			keep = append(keep, i)
		}
	}

	return pc.subset(keep)
}

// meanNeighbourDistances returns, for every point, the mean distance to its k
// nearest other points.
func (pc *PointCloud) meanNeighbourDistances(k int) []float64 {
	b := pc.Bounds()
	size := b.Size()
	volume := max(size.X*size.Y*size.Z, 1e-12)
	// Cell size for about k points per cell if the points filled the box.
	cellSize := math.Cbrt(volume * float64(k) / float64(pc.Len()))
	grid := spatial.NewHashGrid(pc.Points, cellSize)

	meanDistances := make([]float64, pc.Len())
	parallel.For(pc.Len(), func(low, high int) {
		neighbours := make([]int, 0, k+1)

		for i := low; i < high; i++ {
			neighbours = grid.KNearest(pc.Points[i], k+1, neighbours)

			var sum float64
			count := 0
			for _, j := range neighbours {
				if j == i {
					continue
				}

				sum += pc.Points[i].Distance(pc.Points[j])
				count++
			}

			if count > 0 {
				meanDistances[i] = sum / float64(count)
			}
		}
	})

	return meanDistances
}
