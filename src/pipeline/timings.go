package pipeline

import (
	"fmt"
	"sort"
	"strings"
	"time"
)

// Timings is the wall time of each pipeline stage.
type Timings map[string]time.Duration

// String lists the stages in order of duration, longest first.
func (t Timings) String() string {
	names := make([]string, 0, len(t))
	for name := range t {
		names = append(names, name)
	}

	sort.Slice(names, func(a, b int) bool { return t[names[a]] > t[names[b]] })

	var b strings.Builder
	for _, name := range names {
		fmt.Fprintf(&b, "  %-12s %8.2f s\n", name, t[name].Seconds())
	}

	return b.String()
}

// measure runs fn and records its duration under name.
func (t Timings) measure(name string, fn func() error) error {
	start := time.Now()
	err := fn()
	t[name] += time.Since(start)

	return err
}
