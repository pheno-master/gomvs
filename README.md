# Recon3D

3D reconstruction of plants from the JetCobot scans (RGB images with known camera poses).

## Layout

| Path | What it holds | State |
|---|---|---|
| `cmd/projection_check` | draws the plant box and world axes onto every frame to verify poses and calibration | working |
| `cmd/reconstruction` | runs the pipeline | stub |
| `src/camera` | pinhole camera with OpenCV distortion, undistortion map | working, tested |
| `src/dataset` | loads `intrinsics.json`, `poses.json`, `metadata.json` and the images | working, tested |
| `src/geometry` | vectors, 3x3/4x4 matrices, axis-aligned boxes | working, tested |
| `src/image` | RGB, gray and mask images, PNG output, line drawing | working, tested |
| `src/parallel` | splits a loop over the CPU cores | working, tested |
| `src/segment`, `src/hull`, `src/stereo`, `src/filter`, `src/fusion`, `src/volume`, `src/spatial`, `src/cloud`, `src/pipeline` | reconstruction stages | signatures only |

## Scan folder

```
intrinsics.json   fx, fy, cx, cy, width, height, distortion [k1 k2 p1 p2 k3]
poses.json        frames: id, image, stamp, T_world_cam (row-major, optical frame, metres)
metadata.json     scan config; config.obstacle is the plant cylinder
frames/*.png
```

## Commands

```
make check                                   # gofmt, vet, tests
make run_projection_check SCAN=data/scan1    # writes reconstructions/scan1/projection_check/*.png
```
