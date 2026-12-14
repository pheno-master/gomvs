// Command projection_check verifies poses, calibration and conventions before any
// reconstruction. For every frame it draws onto the (undistorted) image:
//
//   - the bounding box around the plant (yellow wireframe),
//   - the box centre (magenta cross),
//   - the world axes at the origin: X red, Y green, Z blue (length -axis).
//
// and prints, per frame, how far the optical axis points away from the box
// centre. If the box sits on the plant in every image, poses and calibration
// are consistent. Typical failures:
//
//   - angle ≈ 90° everywhere           → camera_link used instead of the optical frame
//   - box mirrored / rotated 180°      → axis sign convention wrong
//   - box shifted by a constant offset → hand–eye calibration off
//   - box drifts between frames        → image–pose synchronisation problem
//
// Usage:
//
//	projection_check -data scan_dir [-bbox minx,miny,minz,maxx,maxy,maxz] [-out dir] [-scale 2]
//
// Without -bbox, the box is the plant cylinder the scan was taken with (the
// scan config's obstacle, stored in metadata.json); without that, a 20 cm
// cube at the point the cameras look at.
package main

import (
	"flag"
	"fmt"
	"log"
	"math"
	"os"
	"path/filepath"
	"strconv"
	"strings"

	"github.com/pheno-master/recon3d/src/dataset"
	"github.com/pheno-master/recon3d/src/geometry/aabb"
	"github.com/pheno-master/recon3d/src/geometry/vector"
)

func main() {
	data := flag.String("data", "", "scan folder (required)")
	bboxStr := flag.String("bbox", "", "plant box in metres: minx,miny,minz,maxx,maxy,maxz")
	out := flag.String("out", "", "output folder (default: <data>/projection_check)")
	scale := flag.Int("scale", 1, "downsampling factor (power of two)")
	axis := flag.Float64("axis", 0.05, "length of drawn world axes in metres (0 = off)")
	warnDeg := flag.Float64("warn", 25, "warn when the box centre is this many degrees off-axis")
	flag.Parse()

	if *data == "" {
		flag.Usage()
		os.Exit(2)
	}

	ds, err := dataset.Load(*data)
	if err != nil {
		log.Fatal(err)
	}

	fmt.Printf("loaded %d frames, convention: %q\n", len(ds.Frames), ds.Convention)

	look, rms, ok := ds.EstimateLookAtPoint()
	if ok {
		fmt.Printf("cameras look at (%.3f, %.3f, %.3f) m, rms distance of axes to that point: %.1f mm\n",
			look.X, look.Y, look.Z, rms*1000)
	}

	box, err := chooseBox(*bboxStr, ds, look, ok)
	if err != nil {
		log.Fatal(err)
	}

	if err := ds.LoadImages(dataset.LoadOptions{Scale: *scale, KeepColor: true}); err != nil {
		log.Fatal(err)
	}

	if *out == "" {
		*out = filepath.Join(ds.Root, "projection_check")
	}

	if err := os.MkdirAll(*out, 0o755); err != nil {
		log.Fatal(err)
	}

	centre := box.Center()
	corners := box.Corners()
	fmt.Printf("\n%6s %10s %10s %16s %8s\n", "frame", "angle[°]", "depth[m]", "centre px", "inside")
	warned := 0

	for _, f := range ds.Frames {
		canvas := f.Color.Clone()
		thick := max(1, canvas.Width/400)

		// Box wireframe.
		var px [8][2]int
		var front [8]bool
		for i, c := range corners {
			u, v, d, _ := f.Camera.Project(c)
			px[i] = [2]int{int(math.Round(u)), int(math.Round(v))}
			front[i] = d > 0
		}

		for _, e := range box.Edges() {
			if front[e[0]] && front[e[1]] {
				canvas.DrawThickLine(px[e[0]][0], px[e[0]][1], px[e[1]][0], px[e[1]][1], thick, 255, 220, 0)
			}
		}

		// World axes at the origin.
		if *axis > 0 {
			o := vector.Vector3D{}
			for _, a := range []struct {
				dir     vector.Vector3D
				r, g, b uint8
			}{{vector.Vector3D{X: 1}, 255, 0, 0}, {vector.Vector3D{Y: 1}, 0, 255, 0}, {vector.Vector3D{Z: 1}, 0, 80, 255}} {
				u0, v0, d0, _ := f.Camera.Project(o)
				u1, v1, d1, _ := f.Camera.Project(a.dir.Scale(*axis))
				if d0 > 0 && d1 > 0 {
					canvas.DrawThickLine(int(u0), int(v0), int(u1), int(v1), thick+1, a.r, a.g, a.b)
				}
			}
		}

		// Box centre.
		u, v, d, inside := f.Camera.Project(centre)
		if d > 0 {
			canvas.DrawCross(int(math.Round(u)), int(math.Round(v)), 6*thick, 255, 0, 255)
		}

		angle := f.Camera.AngleTo(centre) * 180 / math.Pi
		flag := ""
		if angle > *warnDeg || !inside {
			flag = "  <-- check"
			warned++
		}

		fmt.Printf("%6d %10.1f %10.3f %7.0f,%-8.0f %8v%s\n", f.ID, angle, d, u, v, inside, flag)

		name := filepath.Join(*out, fmt.Sprintf("%06d.png", f.ID))
		if err := canvas.SavePNG(name); err != nil {
			log.Fatal(err)
		}
	}

	fmt.Printf("\nwrote %d images to %s\n", len(ds.Frames), *out)

	if warned > 0 {
		fmt.Printf("%d frame(s) flagged: inspect those images first\n", warned)
	}
}

// chooseBox picks the box to draw: -bbox if given, else the plant cylinder
// from the scan's metadata, else a 20 cm cube at the look-at point.
func chooseBox(bboxStr string, ds *dataset.Dataset, look vector.Vector3D, lookOK bool) (aabb.AABB, error) {
	if bboxStr != "" {
		return parseBox(bboxStr)
	}

	box, ok, err := ds.PlantBox()
	if err != nil {
		return aabb.AABB{}, err
	}

	if ok {
		fmt.Printf("plant box from metadata.json: (%.3f, %.3f, %.3f) .. (%.3f, %.3f, %.3f) m\n",
			box.Minimum.X, box.Minimum.Y, box.Minimum.Z, box.Maximum.X, box.Maximum.Y, box.Maximum.Z)
		return box, nil
	}

	if !lookOK {
		return aabb.AABB{}, fmt.Errorf("no -bbox, no plant cylinder in metadata.json, and the look-at point could not be estimated")
	}

	fmt.Println("no -bbox and no plant cylinder in metadata.json: using a 20 cm cube at the look-at point")
	h := vector.Vector3D{X: 0.1, Y: 0.1, Z: 0.1}

	return aabb.AABB{Minimum: look.Subtract(h), Maximum: look.Add(h)}, nil
}

func parseBox(s string) (aabb.AABB, error) {
	parts := strings.Split(s, ",")
	if len(parts) != 6 {
		return aabb.AABB{}, fmt.Errorf("-bbox needs 6 comma-separated numbers, got %d", len(parts))
	}

	var v [6]float64
	for i, p := range parts {
		f, err := strconv.ParseFloat(strings.TrimSpace(p), 64)
		if err != nil {
			return aabb.AABB{}, fmt.Errorf("-bbox value %q: %w", p, err)
		}

		v[i] = f
	}

	b := aabb.AABB{Minimum: vector.Vector3D{X: v[0], Y: v[1], Z: v[2]}, Maximum: vector.Vector3D{X: v[3], Y: v[4], Z: v[5]}}
	if !b.Valid() {
		return aabb.AABB{}, fmt.Errorf("-bbox min must be <= max")
	}

	return b, nil
}
