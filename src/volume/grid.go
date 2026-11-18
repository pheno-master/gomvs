package volume

type Grid[T any] struct {
	GridSpecification GridSpecification
	Data              []T
}

func NewGrid[T any](spec GridSpecification) *Grid[T] {
	return &Grid[T]{
		GridSpecification: spec,
		Data:              make([]T, spec.NX*spec.NY*spec.NZ),
	}
}
