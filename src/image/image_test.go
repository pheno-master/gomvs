package image

import (
	"math"
	"path/filepath"
	"testing"

	"github.com/pheno-master/recon3d/src/camera"
)

func TestBilinear(t *testing.T) {
	g := &Gray{Width: 2, Height: 2, Pixels: []float32{0, 1, 2, 3}}
	cases := []struct{ x, y, want float64 }{
		{0, 0, 0}, {1, 0, 1}, {0, 1, 2}, {1, 1, 3}, {0.5, 0.5, 1.5}, {0.25, 0, 0.25},
	}

	for _, c := range cases {
		v, ok := g.Bilinear(c.x, c.y)
		if !ok || math.Abs(float64(v)-c.want) > 1e-6 {
			t.Fatalf("Bilinear(%v, %v) = %v, %v; want %v", c.x, c.y, v, ok, c.want)
		}
	}

	if _, ok := g.Bilinear(1.01, 0); ok {
		t.Fatal("out-of-bounds sample reported ok")
	}
}

func TestDownsample2(t *testing.T) {
	g := &Gray{Width: 4, Height: 2, Pixels: []float32{0, 1, 2, 3, 4, 5, 6, 7}}
	d := g.Downsample2()
	if d.Width != 2 || d.Height != 1 || d.Pixels[0] != 2.5 || d.Pixels[1] != 4.5 {
		t.Fatalf("got %+v", d)
	}

	m := &Mask{Width: 2, Height: 2, Pixels: []uint8{1, 0, 0, 0}}
	if m.Downsample2().Pixels[0] != 0 {
		t.Fatal("1 of 4 should be background")
	}

	m.Pixels[3] = 1
	if m.Downsample2().Pixels[0] != 1 {
		t.Fatal("2 of 4 should be foreground")
	}
}

func TestRemapIdentityWithoutDistortion(t *testing.T) {
	k := camera.Intrinsics{Fx: 50, Fy: 50, Cx: 7.5, Cy: 5.5, Width: 16, Height: 12}
	src := NewRGB(16, 12)
	for i := range src.Pixels {
		src.Pixels[i] = uint8(i * 7)
	}

	out := src.Remap(camera.BuildUndistortMap(k))
	for i := range src.Pixels {
		if out.Pixels[i] != src.Pixels[i] {
			t.Fatalf("pixel byte %d changed: %d -> %d", i, src.Pixels[i], out.Pixels[i])
		}
	}
}

func TestPNGRoundTrip(t *testing.T) {
	src := NewRGB(5, 3)
	for i := range src.Pixels {
		src.Pixels[i] = uint8(17 * i)
	}

	p := filepath.Join(t.TempDir(), "x.png")
	if err := src.SavePNG(p); err != nil {
		t.Fatal(err)
	}

	got, err := LoadRGB(p)
	if err != nil {
		t.Fatal(err)
	}

	for i := range src.Pixels {
		if got.Pixels[i] != src.Pixels[i] {
			t.Fatalf("byte %d: %d != %d", i, got.Pixels[i], src.Pixels[i])
		}
	}
}

func TestDrawLineEndpoints(t *testing.T) {
	m := NewRGB(10, 10)
	m.DrawLine(1, 2, 8, 6, 255, 0, 0)
	for _, p := range [][2]int{{1, 2}, {8, 6}} {
		if r, _, _ := m.At(p[0], p[1]); r != 255 {
			t.Fatalf("endpoint %v not drawn", p)
		}
	}

	// Lines far outside the image must not hang or panic.
	m.DrawLine(-100000, -5, 100000, 5, 0, 255, 0)
}

// Non-square images catch row strides that use Height where Width is meant.
func TestRGBAtNonSquare(t *testing.T) {
	m := NewRGB(5, 3)
	m.Set(4, 2, 10, 20, 30)
	m.Set(1, 1, 40, 50, 60)

	if r, g, b := m.At(4, 2); r != 10 || g != 20 || b != 30 {
		t.Fatalf("At(4, 2) = %d %d %d, want 10 20 30", r, g, b)
	}

	if r, g, b := m.At(1, 1); r != 40 || g != 50 || b != 60 {
		t.Fatalf("At(1, 1) = %d %d %d, want 40 50 60", r, g, b)
	}
}

func TestMaskDownsample2NonSquare(t *testing.T) {
	// 6x2 mask: only the right-most 2x2 block is foreground.
	m := NewMask(6, 2)
	for _, i := range []int{4, 5, 10, 11} {
		m.Pixels[i] = 1
	}

	d := m.Downsample2()
	want := []uint8{0, 0, 1}
	for i := range want {
		if d.Pixels[i] != want[i] {
			t.Fatalf("downsampled mask = %v, want %v", d.Pixels, want)
		}
	}
}

func TestToGrayWeights(t *testing.T) {
	m := NewRGB(2, 1)
	m.Set(0, 0, 255, 255, 255)
	m.Set(1, 0, 0, 255, 0)

	g := m.ToGray()
	if math.Abs(float64(g.Pixels[0])-1) > 1e-6 || math.Abs(float64(g.Pixels[1])-lumaGreen) > 1e-6 {
		t.Fatalf("gray = %v, want [1 %v]", g.Pixels, lumaGreen)
	}
}

// Sources a hair outside the outer pixel centres (as fused multiply-add on
// arm64 produces) must still sample the border pixels, not leave them black.
func TestRemapBorderRounding(t *testing.T) {
	src := NewRGB(3, 2)
	for i := range src.Pixels {
		src.Pixels[i] = 100
	}

	um := &camera.UndistortMap{
		Width: 2, Height: 1,
		SourceX: []float32{-1e-6, 2 + 1e-6},
		SourceY: []float32{-1e-6, 1 + 1e-6},
	}

	out := src.Remap(um)
	for i, v := range out.Pixels {
		if v != 100 {
			t.Fatalf("byte %d = %d, want 100 (border sample dropped)", i, v)
		}
	}

	um.SourceX[0] = -0.6 // more than half a pixel outside: no sample
	if out := src.Remap(um); out.Pixels[0] != 0 {
		t.Fatalf("source outside the image sampled: %d", out.Pixels[0])
	}
}
