package viamboatbase

import (
	"time"
)

type pidState struct {
	// config
	proportionalGain float64
	integralGain     float64
	derivativeGain   float64

	minOutput, maxOutput float64

	// state
	integral      float64
	previousError float64
}

// setDefaults sets the forward-speed gains: power per m/s of speed error.
func (pid *pidState) setDefaults() {
	pid.proportionalGain = 0.08
	pid.integralGain = 0.075
	pid.derivativeGain = 0.0001

	pid.minOutput = -1
	pid.maxOutput = 1
}

// setAngularDefaults sets the turn-rate gains: power per deg/s of rate error.
// They are much lower than the speed gains because the error is in degrees:
// a small twin-motor boat can spin at 100 deg/s or more on full differential
// thrust, so 0.08 per deg/s is a loop gain near 10 and the boat hunts from
// side to side. Mostly integral, so the turn rate is reached smoothly.
func (pid *pidState) setAngularDefaults() {
	pid.setDefaults()
	pid.proportionalGain = 0.01
	pid.integralGain = 0.03
}

// apply overrides the gains with the nonzero ones in cfg.
func (pid *pidState) apply(cfg *PIDConfig) {
	if cfg == nil {
		return
	}
	if cfg.P > 0 {
		pid.proportionalGain = cfg.P
	}
	if cfg.I > 0 {
		pid.integralGain = cfg.I
	}
	if cfg.D > 0 {
		pid.derivativeGain = cfg.D
	}
}

// reset clears the accumulated state, keeping the gains.
func (pid *pidState) reset() {
	pid.integral = 0
	pid.previousError = 0
}

func (pid *pidState) Control(target, current float64, timeSinceLastCall time.Duration) float64 {

	error := target - current

	p := pid.proportionalGain * error

	pid.integral += error * timeSinceLastCall.Seconds()
	// Anti-windup: the integral term alone never asks for more than full
	// output, so a goal that can't be reached doesn't bank up error that then
	// has to be unwound.
	if pid.integralGain > 0 {
		if lim := pid.maxOutput / pid.integralGain; pid.maxOutput != 0 && pid.integral > lim {
			pid.integral = lim
		}
		if lim := pid.minOutput / pid.integralGain; pid.minOutput != 0 && pid.integral < lim {
			pid.integral = lim
		}
	}
	i := pid.integralGain * pid.integral

	d := pid.derivativeGain * (error - pid.previousError) / timeSinceLastCall.Seconds()
	pid.previousError = error

	n := p + i + d

	if pid.minOutput != 0 && n < pid.minOutput {
		n = pid.minOutput
	}

	if pid.maxOutput != 0 && n > pid.maxOutput {
		n = pid.maxOutput
	}

	return n
}
