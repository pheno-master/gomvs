package fusion

import (
	"github.com/pheno-master/gomvs/src/cloud"
	"github.com/pheno-master/gomvs/src/dataset"
	"github.com/pheno-master/gomvs/src/geometry/vector"
	"github.com/pheno-master/gomvs/src/stereo"
)

// FusePoints lifts every depth of every map to a world point, coloured from
// the frame's colour image (if loaded) and with a normal from the depth map's
// neighbouring pixels, turned towards the camera.
func FusePoints(maps []*stereo.DepthMap, frames []*dataset.Frame) *cloud.PointCloud {
	out := &cloud.PointCloud{}

	for f, depthMap := range maps {
		frame := frames[f]
		withColor := frame.Color != nil
		width := depthMap.Width

		for y := range depthMap.Height {
			for x := range width {
				depth := float64(depthMap.Depth[y*width+x])
				if depth <= 0 {
					continue
				}

				point := frame.Camera.Unproject(float64(x), float64(y), depth)
				normal, ok := depthNormal(depthMap, frame, x, y, point)
				if !ok {
					continue
				}

				out.Points = append(out.Points, point)
				out.Normals = append(out.Normals, normal)

				if withColor {
					r, g, b := frame.Color.At(x, y)
					out.Colors = append(out.Colors, [3]uint8{r, g, b})
				}
			}
		}
	}

	if len(out.Colors) != len(out.Points) {
		out.Colors = nil
	}

	return out
}

// depthNormal estimates the surface normal at (x, y) from the right and lower
// neighbours (or left and upper at the border). ok is false if they have no depth.
func depthNormal(depthMap *stereo.DepthMap, frame *dataset.Frame, x, y int, point vector.Vector3D) (vector.Vector3D, bool) {
	dx, dy := 1, 1
	if x+1 >= depthMap.Width {
		dx = -1
	}

	if y+1 >= depthMap.Height {
		dy = -1
	}

	depthX := float64(depthMap.Depth[y*depthMap.Width+x+dx])
	depthY := float64(depthMap.Depth[(y+dy)*depthMap.Width+x])
	if depthX <= 0 || depthY <= 0 {
		return vector.Vector3D{}, false
	}

	alongX := frame.Camera.Unproject(float64(x+dx), float64(y), depthX).Subtract(point).Scale(float64(dx))
	alongY := frame.Camera.Unproject(float64(x), float64(y+dy), depthY).Subtract(point).Scale(float64(dy))
	normal := alongX.Cross(alongY)
	if normal.Norm() == 0 {
		return vector.Vector3D{}, false
	}

	normal = normal.Normalize()
	if normal.Dot(frame.Camera.Center.Subtract(point)) < 0 {
		normal = normal.Negative()
	}

	return normal, true
}
