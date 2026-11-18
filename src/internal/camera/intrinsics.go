package camera

type Intrinsics struct {
	Fx                     float64    `json:"fx"`
	Fy                     float64    `json:"fy"`
	Cx                     float64    `json:"cx"`
	Cy                     float64    `json:"cy"`
	Width                  int        `json:"width"`
	Height                 int        `json:"height"`
	DistortionCoefficients [5]float64 `json:"distortion_coefficients"`
}
