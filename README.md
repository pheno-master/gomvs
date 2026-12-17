# Go MVS

3D reconstruction of plants from the JetCobot scans (RGB images with known camera poses).

## Pipeline

```
images ──► undistort, downsample ──► [segment] ──► [visual hull] ──► depth bounds (hull or plant box)
                                                                         │
                     cloud.ply ◄── clean-up ◄── fusion ◄── consistency ◄─┴─ plane-sweep stereo
                                (crop, voxel,  (points    filter            (NCC, neighbors
                                 outliers)      or TSDF)                     by viewing angle)
```

- **Stereo:** for every view, fronto-parallel planes are swept through its depth range (uniform in inverse
  depth). Each neighbor image is warped into the view through the plane's homography, and compared with
  NCC over a square window (box filters on integral images, so the cost does not depend on the window size).
  A depth's score is the mean of the best `TopK` neighbor scores; the best depth is refined with a parabola.
- **Depth bounds:** per pixel, from the visual hull rendered into the view (`-hull-bounds`), or from the plant
  box (default), never nearer than `MinimumDepth`.
- **Consistency:** a depth is kept if enough neighbor depth maps agree (round trip within 1.5 px, depth within 1%).
- **Fusion:** every kept depth becomes a coloured point with a normal (`points`), or depths are averaged in a
  TSDF and the zero crossings extracted (`tsdf`).

## Layout

| Path | What it holds |
|---|---|
| `cmd/projection_check` | draws the plant box and world axes onto every frame to verify poses and calibration |
| `cmd/reconstruction` | runs the pipeline on one scan, writes `cloud.ply` (and depth maps, masks, hull) |
| `src/camera` | pinhole camera with OpenCV distortion, undistortion map |
| `src/dataset` | loads a scan folder (`LoadFrom` for other intrinsics/poses files) and its images |
| `src/geometry` | vectors, 3x3/4x4 matrices, axis-aligned boxes |
| `src/image` | RGB, gray and mask images, PNG output, line drawing |
| `src/parallel` | splits a loop over the CPU cores |
| `src/segment` | plant masks: excess green + Otsu or an HSV range, morphology, small-region removal |
| `src/volume` | voxel grids |
| `src/hull` | visual hull by voxel carving, depth bounds (rendered hull or plant box) |
| `src/stereo` | neighbor selection and plane-sweep depth maps |
| `src/filter` | geometric consistency, mask and depth-bound filters |
| `src/fusion` | depth maps to points, TSDF |
| `src/spatial` | hash grid for k-nearest-neighbor queries |
| `src/cloud` | point cloud: crop, voxel downsampling, outlier removal, PLY output |
| `src/pipeline` | configuration (`DefaultConfig`) and the stages, with timings |

## Scan folder

```
intrinsics.json             fx, fy, cx, cy, width, height, distortion [k1 k2 p1 p2 k3] (as captured: nominal)
intrinsics_calibrated.json  same format, from the checkerboard calibration
poses.json                  frames: id, image, stamp, T_world_cam (row-major, optical frame, metres)
poses_refined.json          same format, after bundle adjustment
metadata.json               scan config; config.obstacle is the plant cylinder
frames/*.png
```

## Commands

```
make check                                    # gofmt, vet, tests
make run_projection_check SCAN=data/scan1     # reconstructions/scan1/projection_check/*.png
make run_reconstruction SCAN=data/scan1       # reconstructions/scan1/cloud.ply, depth/, depth_raw/, mask/
./reconstruction -h                           # all options (scale, voxel, depths, neighbors, fusion, hull, ...)
```
