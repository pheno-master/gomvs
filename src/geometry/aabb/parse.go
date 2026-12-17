package aabb

import (
	"fmt"
	"strconv"
	"strings"

	"github.com/pheno-master/gomvs/src/geometry/vector"
)

// Parse reads a box from "minx,miny,minz,maxx,maxy,maxz" (e.g. a command-line flag).
func Parse(s string) (AABB, error) {
	parts := strings.Split(s, ",")
	if len(parts) != 6 {
		return AABB{}, fmt.Errorf("box needs 6 comma-separated numbers, got %d", len(parts))
	}

	var v [6]float64
	for i, p := range parts {
		f, err := strconv.ParseFloat(strings.TrimSpace(p), 64)
		if err != nil {
			return AABB{}, fmt.Errorf("box value %q: %w", p, err)
		}

		v[i] = f
	}

	b := AABB{Minimum: vector.Vector3D{X: v[0], Y: v[1], Z: v[2]}, Maximum: vector.Vector3D{X: v[3], Y: v[4], Z: v[5]}}
	if !b.Valid() {
		return AABB{}, fmt.Errorf("box minimum must be <= maximum")
	}

	return b, nil
}
