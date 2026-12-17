package hull

type Parameters struct {
	MaskDilate              int  // grow each mask by this many pixels before carving (pose and mask errors)
	MinimumViews            int  // voxels seen by fewer views are removed in Finalize (unconstrained)
	CarveOutsideFieldOfView bool // carve voxels a view cannot see; only right if every view sees the whole plant
}
