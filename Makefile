SCAN ?= data/scan1
OUT  ?= reconstructions/$(notdir $(SCAN))

test:
	@go test -v ./... --cover

check:
	@test -z "$$(gofmt -l .)" || (gofmt -l . && false)
	@go vet ./...
	@go test ./...

projection_check:
	@GOEXPERIMENT=simd GOOS=linux GOARCH=arm64 CGO_ENABLED=0 go build ./cmd/projection_check

# Without -bbox, projection_check draws the plant cylinder from the scan's metadata.json.
run_projection_check: projection_check
	@./projection_check -data $(SCAN) -out $(OUT)/projection_check -scale 1

reconstruction:
	@GOEXPERIMENT=simd GOOS=linux GOARCH=arm64 CGO_ENABLED=0 go build ./cmd/reconstruction

run_reconstruction: reconstruction
	@./reconstruction

.PHONY: test check projection_check run_projection_check reconstruction run_reconstruction
