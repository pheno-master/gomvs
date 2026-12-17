package volume

// Grid holds one value per voxel of its specification, indexed with
// GridSpecification.Index.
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

// Fill sets every voxel to value.
func (g *Grid[T]) Fill(value T) {
	for i := range g.Data {
		g.Data[i] = value
	}
}
