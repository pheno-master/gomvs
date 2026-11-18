package camera

type UndistortMap struct {
	MapX [][]float32 `json:"map_x"`
	MapY [][]float32 `json:"map_y"`
}

func BuildUndistortMap(intrinsics Intrinsics) UndistortMap {
	return UndistortMap{}
}
