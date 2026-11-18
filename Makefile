test:
	@go test -v ./... --cover

projection_check:
	@GOEXPERIMENT=simd go run ./cmd/projection_check -data data/scan1 -bbox minx,miny,minz,maxx,maxy,maxz -out reconstructions/scan1 -scale 1

build:
	@GOEXPERIMENT=simd go build ./cmd/reconstruction

.PHONY: test projection_check build
