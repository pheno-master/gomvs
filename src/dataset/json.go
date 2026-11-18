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
		return nil, "", fmt.Errorf("poses.json: %w", err)
	}
	return arr, "", nil
}
