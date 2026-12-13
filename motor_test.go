package viamboatbase

import (
	"fmt"
	"math"
	"testing"

	"go.viam.com/test"
)

const testTheta = .01

func TestMotorWeights(t *testing.T) {
	type d struct {
		cfg MotorConfig
		res motorWeights
	}

	tests := []d{
		{
			MotorConfig{
				XOffsetMM:    0,
				YOffsetMM:    -10,
				AngleDegrees: 0,
				Weight:       1,
			},
			motorWeights{0, 1, 0},
		},
		{
			MotorConfig{
				XOffsetMM:    0,
				YOffsetMM:    -10,
				AngleDegrees: 180,
				Weight:       1,
			},
			motorWeights{0, -1, 0},
		},
		{
			MotorConfig{
				AngleDegrees: 45,
				Weight:       math.Sqrt(2),
			},
			motorWeights{1, 1, 0},
		},
		{
			MotorConfig{
				XOffsetMM:    -10,
				YOffsetMM:    -10,
				AngleDegrees: 45,
				Weight:       math.Sqrt(2),
			},
			motorWeights{1, 1, 0},
		},

		{
			MotorConfig{
				AngleDegrees: 1, // this should be almost entirely linearY
				Weight:       1,
			},
			motorWeights{.017, .99, 0},
		},
		{
			MotorConfig{
				XOffsetMM:    0,
				YOffsetMM:    -10,
				AngleDegrees: 90,
				Weight:       1,
			},
			// a stern thruster pushing to starboard swings the bow to port:
			// counter-clockwise, positive
			motorWeights{1, 0, 1},
		},
		{
			// the same thruster at the bow swings the bow to starboard
			MotorConfig{
				XOffsetMM:    0,
				YOffsetMM:    10,
				AngleDegrees: 90,
				Weight:       1,
			},
			motorWeights{1, 0, -1},
		},
		{
			// a port motor pushing forward turns the boat clockwise, wherever
			// it sits fore and aft
			MotorConfig{XOffsetMM: -6, YOffsetMM: -8, Weight: 1},
			motorWeights{0, 1, -.6},
		},
		{
			MotorConfig{XOffsetMM: -6, YOffsetMM: 8, Weight: 1},
			motorWeights{0, 1, -.6},
		},
		{
			MotorConfig{XOffsetMM: 6, YOffsetMM: -8, Weight: 1},
			motorWeights{0, 1, .6},
		},
	}

	for _, x := range tests {
		t.Run(fmt.Sprintf("%#v", x), func(t *testing.T) {
			w := x.cfg.computeWeights(10)
			test.That(t, w.angular, test.ShouldAlmostEqual, x.res.angular, testTheta)
			test.That(t, w.linearX, test.ShouldAlmostEqual, x.res.linearX, testTheta)
			test.That(t, w.linearY, test.ShouldAlmostEqual, x.res.linearY, testTheta)
		})
	}
}
