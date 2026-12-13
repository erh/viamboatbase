package viamboatbase

import (
	"math"

	"go.viam.com/rdk/utils"
)

type motorWeights struct {
	linearX float64
	linearY float64
	angular float64
}

func (mw *motorWeights) diff(other motorWeights) float64 {
	return math.Sqrt(math.Pow(mw.linearX-other.linearX, 2) +
		math.Pow(mw.linearY-other.linearY, 2) +
		math.Pow(mw.angular-other.angular, 2))
}

type MotorConfig struct {
	Name         string
	XOffsetMM    float64 `json:"x_offset_mm"`
	YOffsetMM    float64 `json:"y_offset_mm"`
	AngleDegrees float64 `json:"angle_degs"` // 0 is thrusting forward, 90 is thrusting to starboard, or positive x
	Weight       float64
}

// percentDistanceFromCenterOfMass: if the boat is a circle with a radius of 5m,
// this is the distance from center in m / 5m.
func (mc *MotorConfig) computeWeights(radius float64) motorWeights {
	x := math.Sin(utils.DegToRad(mc.AngleDegrees)) * mc.Weight
	y := math.Cos(utils.DegToRad(mc.AngleDegrees)) * mc.Weight

	// Bearing of the motor from the center of mass: 0 is dead ahead, 90 is to
	// starboard. Atan2 keeps the sign right for motors behind the center
	// (negative y); a plain Atan(x/y) mirrors them, which reverses the turn
	// direction of a stern-mounted pair.
	angleFromCenter := utils.RadToDeg(math.Atan2(mc.XOffsetMM, mc.YOffsetMM))

	percentDistanceFromCenterOfMass := math.Hypot(mc.XOffsetMM, mc.YOffsetMM) / radius

	angleOffset := mc.AngleDegrees - angleFromCenter

	// angular is positive when the motor's forward thrust turns the boat
	// counter-clockwise (to port), as the base API defines positive angular Z.
	return motorWeights{
		linearX: x,
		linearY: y,
		angular: -1 * percentDistanceFromCenterOfMass * mc.Weight * math.Sin(utils.DegToRad(angleOffset)),
	}
}
