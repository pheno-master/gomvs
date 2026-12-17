SCAN ?= data/scan1
OUT  ?= reconstructions/$(notdir $(SCAN))
# The plant box of the APW scans: 5 mm above the checkerboard (z = -0.747) to the top of the plant.
BBOX ?= -0.22,-0.22,-0.742,0.22,0.22,-0.43

# Build target: mac (native) or jetson (Linux arm64).
# Jetson binaries get a _jetson suffix.
TARGET ?= mac
ifeq ($(TARGET),mac)
BUILD_ENV     := GOEXPERIMENT=simd
BINARY_SUFFIX :=
else ifeq ($(TARGET),jetson)
BUILD_ENV     := GOEXPERIMENT=simd GOOS=linux GOARCH=arm64 CGO_ENABLED=0
BINARY_SUFFIX := _jetson
else
$(error TARGET must be mac or jetson, not "$(TARGET)")
endif

test:
	@go test -v ./... --cover

check:
	@test -z "$$(gofmt -l .)" || (gofmt -l . && false)
	@go vet ./...
	@go test ./...

projection_check:
	@$(BUILD_ENV) go build -o projection_check$(BINARY_SUFFIX) ./cmd/projection_check

# Without -bbox, projection_check draws the plant cylinder from the scan's metadata.json.
run_projection_check: projection_check
	@./projection_check$(BINARY_SUFFIX) -data $(SCAN) -out $(OUT)/projection_check -scale 1

reconstruction:
	@$(BUILD_ENV) go build -o reconstruction$(BINARY_SUFFIX) ./cmd/reconstruction

# Uses intrinsics_calibrated.json and poses_refined.json in the scan folder.
run_reconstruction: reconstruction
	@./reconstruction$(BINARY_SUFFIX) -data $(SCAN) -out $(OUT) -bbox=$(BBOX) -save-depths

# Both binaries, e.g. make build TARGET=jetson
build: projection_check reconstruction

.PHONY: test check build projection_check run_projection_check reconstruction run_reconstruction