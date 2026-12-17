package spatial

import (
	"math/rand"
	"sort"
	"testing"

	"github.com/pheno-master/gomvs/src/geometry/vector"
)

func TestKNearestMatchesBruteForce(t *testing.T) {
	rng := rand.New(rand.NewSource(1))
	points := make([]vector.Vector3D, 500)
	for i := range points {
		points[i] = vector.Vector3D{X: rng.Float64(), Y: rng.Float64(), Z: 0.2 * rng.Float64()}
	}

	grid := NewHashGrid(points, 0.05)
	var out []int

	for trial := 0; trial < 20; trial++ {
		query := vector.Vector3D{X: rng.Float64(), Y: rng.Float64(), Z: 0.1}
		out = grid.KNearest(query, 7, out)

		indices := make([]int, len(points))
		for i := range indices {
			indices[i] = i
		}

		sort.Slice(indices, func(a, b int) bool { return points[indices[a]].Distance(query) < points[indices[b]].Distance(query) })

		if len(out) != 7 {
			t.Fatalf("got %d neighbours, want 7", len(out))
		}

		for i := range out {
			if out[i] != indices[i] {
				t.Fatalf("trial %d: neighbour %d is %d, brute force says %d", trial, i, out[i], indices[i])
			}
		}
	}
}
