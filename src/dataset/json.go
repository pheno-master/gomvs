package dataset

import (
	"encoding/json"
	"fmt"
	"os"
	"path/filepath"
)

type frameJSON struct {
	ID        int       `json:"id"`
	Image     string    `json:"image"`
	Mask      string    `json:"mask,omitempty"`
	Stamp     float64   `json:"stamp"`
	TWorldCam []float64 `json:"T_world_cam"`
}

type posesJSON struct {
	Convention string      `json:"convention"`
	Frames     []frameJSON `json:"frames"`
}

// obstacleJSON is the plant cylinder of the scan config, as stored in metadata.json under
// config.obstacle: centre, radius and height in the world frame of the poses.
type obstacleJSON struct {
	Enabled bool      `json:"enabled"`
	Center  []float64 `json:"center"`
	Radius  float64   `json:"radius"`
	Height  float64   `json:"height"`
}

func readJSON(path string, v any) error {
	b, err := os.ReadFile(path)
	if err != nil {
		return err
	}

	if err := json.Unmarshal(b, v); err != nil {
		return fmt.Errorf("%s: %w", filepath.Base(path), err)
	}

	return nil
}

func readPoses(path string) ([]frameJSON, string, error) {
	b, err := os.ReadFile(path)
	if err != nil {
		return nil, "", err
	}

	var obj posesJSON
	if err := json.Unmarshal(b, &obj); err == nil && obj.Frames != nil {
		return obj.Frames, obj.Convention, nil
	}

	var arr []frameJSON
	if err := json.Unmarshal(b, &arr); err != nil {
		return nil, "", fmt.Errorf("%s: %w", filepath.Base(path), err)
	}

	return arr, "", nil
}
