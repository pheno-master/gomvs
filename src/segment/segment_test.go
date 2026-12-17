package segment

import (
	"testing"

	"github.com/pheno-master/gomvs/src/image"
)

func maskFromRows(rows ...string) *image.Mask {
	m := image.NewMask(len(rows[0]), len(rows))
	for y, row := range rows {
		for x, c := range row {
			if c == '#' {
				m.Pixels[y*m.Width+x] = 1
			}
		}
	}

	return m
}

func rowsOf(m *image.Mask) []string {
	var rows []string
	for y := range m.Height {
		row := make([]byte, m.Width)
		for x := range m.Width {
			row[x] = '.'
			if m.Pixels[y*m.Width+x] != 0 {
				row[x] = '#'
			}
		}

		rows = append(rows, string(row))
	}

	return rows
}

func assertMask(t *testing.T, got *image.Mask, want ...string) {
	t.Helper()
	for y, row := range rowsOf(got) {
		if row != want[y] {
			t.Fatalf("mask:\n%v\nwant:\n%v", rowsOf(got), want)
		}
	}
}

func TestDilateAndErode(t *testing.T) {
	m := maskFromRows(
		".....",
		".....",
		"..#..",
		".....",
		".....",
	)

	assertMask(t, Dilate(m, 1),
		".....",
		".###.",
		".###.",
		".###.",
		".....",
	)

	assertMask(t, Erode(Dilate(m, 1), 1),
		".....",
		".....",
		"..#..",
		".....",
		".....",
	)
}

func TestErodeKeepsForegroundAtImageBorder(t *testing.T) {
	m := maskFromRows(
		"###..",
		"###..",
		"###..",
	)

	assertMask(t, Erode(m, 1),
		"##...",
		"##...",
		"##...",
	)
}

func TestOpenRemovesSpeck(t *testing.T) {
	m := maskFromRows(
		"#.....",
		"...###",
		"...###",
		"...###",
	)

	assertMask(t, Open(m, 1),
		"......",
		"...###",
		"...###",
		"...###",
	)
}

func TestKeepLargeComponents(t *testing.T) {
	m := maskFromRows(
		"##...#",
		"##....",
		"#....#",
	)

	assertMask(t, KeepLargeComponents(m, 3),
		"##....",
		"##....",
		"#.....",
	)
}

func TestOtsuSeparatesTwoLevels(t *testing.T) {
	g := image.NewGray(10, 1)
	for i := range g.Pixels {
		g.Pixels[i] = 0.1
		if i >= 6 {
			g.Pixels[i] = 0.8
		}
	}

	threshold := Otsu(g)
	if threshold <= 0.1 || threshold >= 0.8 {
		t.Fatalf("threshold %v, want between the two levels", threshold)
	}

	if Threshold(g, threshold).Count() != 4 {
		t.Fatal("threshold does not split the two levels")
	}
}

func TestExcessGreen(t *testing.T) {
	rgb := image.NewRGB(3, 1)
	rgb.Set(0, 0, 40, 200, 40)   // leaf
	rgb.Set(1, 0, 200, 200, 200) // white board
	rgb.Set(2, 0, 0, 0, 0)       // black pot

	g := ExcessGreen(rgb)
	if g.Pixels[0] < 0.5 || g.Pixels[1] != 0 || g.Pixels[2] != 0 {
		t.Fatalf("excess green %v", g.Pixels)
	}
}

func TestHSVRange(t *testing.T) {
	rgb := image.NewRGB(2, 1)
	rgb.Set(0, 0, 40, 200, 40) // green: hue 120
	rgb.Set(1, 0, 200, 40, 40) // red: hue 0

	m := HSVRange(rgb, [3]float32{90, 0.3, 0.2}, [3]float32{150, 1, 1})
	if m.Pixels[0] != 1 || m.Pixels[1] != 0 {
		t.Fatalf("mask %v", m.Pixels)
	}
}
