package parallell

import (
	"runtime"
	"sync"
)

// For splits [0, n) into contiguous chunks and calls fn(lo, hi) for each chunk
// on its own goroutine, using up to runtime.NumCPU() workers. It returns when
// all chunks are done. fn must be safe to run concurrently on disjoint ranges.
func For(n int, fn func(low, high int)) {
	ForWorkers(n, runtime.NumCPU(), fn)
}

// ForWorkers is For with an explicit worker count (1 = run serially, which
// is handy when debugging).
func ForWorkers(n, workers int, fn func(low, high int)) {
	if n <= 0 {
		return
	}

	if workers < 1 {
		workers = 1
	}

	if workers > n {
		workers = n
	}

	if workers == 1 {
		fn(0, n)
		return
	}

	chunk := (n + workers - 1) / workers
	var wg sync.WaitGroup
	for low := 0; low < n; low += chunk {
		high := low + chunk
		if high > n {
			high = n
		}

		wg.Add(1)
		go func(low, high int) {
			defer wg.Done()
			fn(low, high)
		}(low, high)
	}

	wg.Wait()
}
