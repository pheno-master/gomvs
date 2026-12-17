package cloud

import (
	"os"
	"path/filepath"
	"strings"
	"testing"

	"github.com/pheno-master/gomvs/src/geometry/aabb"
	"github.com/pheno-master/gomvs/src/geometry/vector"
)

func TestCropKeepsColoursAligned(t *testing.T) {
	pc := &PointCloud{
		Points: []vector.Vector3D{{X: 0}, {X: 5}, {X: 0.5}},
		Colors: [][3]uint8{{1, 1, 1}, {2, 2, 2}, {3, 3, 3}},
	}
	box := aabb.AABB{Minimum: vector.Vector3D{X: -1, Y: -1, Z: -1}, Maximum: vector.Vector3D{X: 1, Y: 1, Z: 1}}

	out := pc.Crop(&box)
	if out.Len() != 2 || out.Colors[1] != [3]uint8{3, 3, 3} {
		t.Fatalf("crop gave %v %v", out.Points, out.Colors)
	}
}

func TestVoxelDownsampleAverages(t *testing.T) {
	pc := &PointCloud{
		Points: []vector.Vector3D{{X: 0.01}, {X: 0.03}, {X: 0.51}},
		Colors: [][3]uint8{{0, 0, 0}, {100, 100, 100}, {7, 7, 7}},
	}

	out := pc.VoxelDownsample(0.1)
	if out.Len() != 2 {
		t.Fatalf("%d points, want 2", out.Len())
	}

	if !out.Points[0].ApproximatelyEqual(vector.Vector3D{X: 0.02}, 1e-12) || out.Colors[0] != [3]uint8{50, 50, 50} {
		t.Fatalf("first voxel %v %v, want (0.02, 0, 0) and 50", out.Points[0], out.Colors[0])
	}
}

func TestRemoveOutliersDropsIsolatedPoint(t *testing.T) {
	pc := &PointCloud{}
	for i := range 10 {
		for j := range 10 {
			pc.Points = append(pc.Points, vector.Vector3D{X: float64(i) * 0.01, Y: float64(j) * 0.01})
		}
	}

	pc.Points = append(pc.Points, vector.Vector3D{X: 1, Y: 1, Z: 1})
	out := pc.RemoveOutliers(4, 2)

	if out.Len() != 100 {
		t.Fatalf("%d points left, want the 100 grid points", out.Len())
	}

	for _, p := range out.Points {
		if p.Z != 0 {
			t.Fatal("isolated point was kept")
		}
	}
}

func TestWritePLYHeader(t *testing.T) {
	pc := &PointCloud{Points: []vector.Vector3D{{X: 1, Y: 2, Z: 3}}, Colors: [][3]uint8{{4, 5, 6}}}
	path := filepath.Join(t.TempDir(), "cloud.ply")

	if err := pc.WritePLY(path, false); err != nil {
		t.Fatal(err)
	}

	b, err := os.ReadFile(path)
	if err != nil {
		t.Fatal(err)
	}

	text := string(b)
	if !strings.Contains(text, "element vertex 1") || !strings.Contains(text, "property uchar red") || !strings.HasSuffix(text, "1 2 3 4 5 6\n") {
		t.Fatalf("unexpected PLY:\n%s", text)
	}
}
