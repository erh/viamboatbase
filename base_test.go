package viamboatbase

import (
	"testing"

	"github.com/golang/geo/r3"
	"go.viam.com/test"

	"go.viam.com/rdk/spatialmath"
)

func TestComputeNextPower(t *testing.T) {
	state := &boatState{
		velocityAngularGoal: r3.Vector{Z: 5},
	}
	state.angularPID.setAngularDefaults()
	state.linearPID.setDefaults()

	_, a := computeNextPower(
		state,
		r3.Vector{},
		spatialmath.AngularVelocity{},
		nil,
	)
	// p .01*5 + i .03*5*.1s + d .0001*5/.1s
	test.That(t, a.Z, test.ShouldAlmostEqual, .07, .001)
}

func TestComputeNextPowerLinearUnits(t *testing.T) {
	// The goal is mm/s and the sensor reports m/s: a boat already doing the
	// 1 m/s it was asked for needs no more power.
	state := &boatState{velocityLinearGoal: r3.Vector{Y: 1000}}
	state.angularPID.setDefaults()
	state.linearPID.setDefaults()

	l, _ := computeNextPower(state, r3.Vector{Y: 1}, spatialmath.AngularVelocity{}, nil)
	test.That(t, l.Y, test.ShouldAlmostEqual, 0)

	// From rest it asks for a little power, not full throttle.
	l, _ = computeNextPower(state, r3.Vector{}, spatialmath.AngularVelocity{}, nil)
	test.That(t, l.Y, test.ShouldBeGreaterThan, 0)
	test.That(t, l.Y, test.ShouldBeLessThan, .5)
}

func TestUpdateVelocityGoalForHeading(t *testing.T) {
	state := &boatState{spinVelocity: 10}

	// Heading is clockwise of the goal: turn counter-clockwise (positive).
	state.compassGoal = 90
	updateVelocityGoalForHeading(state, 120)
	test.That(t, state.velocityAngularGoal.Z, test.ShouldEqual, 10)

	updateVelocityGoalForHeading(state, 60)
	test.That(t, state.velocityAngularGoal.Z, test.ShouldEqual, -10)

	// Across north it takes the short way round.
	state.compassGoal = 350
	updateVelocityGoalForHeading(state, 10)
	test.That(t, state.velocityAngularGoal.Z, test.ShouldEqual, 10)
	state.compassGoal = 10
	updateVelocityGoalForHeading(state, 350)
	test.That(t, state.velocityAngularGoal.Z, test.ShouldEqual, -10)

	// Close in it slows down, and on the goal it holds still.
	state.compassGoal = 90
	updateVelocityGoalForHeading(state, 93)
	test.That(t, state.velocityAngularGoal.Z, test.ShouldAlmostEqual, 6)
	updateVelocityGoalForHeading(state, 90.5)
	test.That(t, state.velocityAngularGoal.Z, test.ShouldEqual, 0)

	test.That(t, normalizeHeading(-30), test.ShouldEqual, 330)
	test.That(t, normalizeHeading(400), test.ShouldEqual, 40)
}

func TestStopTakesControlLoopOffMotors(t *testing.T) {
	b := &boat{}
	b.state.angularPID.setDefaults()
	b.state.linearPID.setDefaults()
	b.state.controlState = controlVelocity
	b.state.velocityLinearGoal = r3.Vector{Y: 1000}
	// build up integral, as a run would
	for i := 0; i < 20; i++ {
		computeNextPower(&b.state, r3.Vector{}, spatialmath.AngularVelocity{}, nil)
	}
	test.That(t, b.state.linearPID.integral, test.ShouldBeGreaterThan, 0)
	gen := b.state.generation

	b.stopControlInLock()

	test.That(t, b.state.controlState, test.ShouldEqual, controlNone)
	test.That(t, b.state.generation, test.ShouldEqual, gen+1)
	test.That(t, b.state.linearPID.integral, test.ShouldEqual, 0)
	test.That(t, b.state.velocityLinearGoal.Y, test.ShouldEqual, 0)
}

func TestPIDIntegralIsBounded(t *testing.T) {
	pid := pidState{}
	pid.setDefaults()
	for i := 0; i < 10000; i++ {
		pid.Control(100, 0, pidLoopTime)
	}
	test.That(t, pid.integral*pid.integralGain, test.ShouldAlmostEqual, pid.maxOutput)
}

func TestPIDConfigOverrides(t *testing.T) {
	pid := pidState{}
	pid.setAngularDefaults()
	test.That(t, pid.proportionalGain, test.ShouldEqual, .01)
	test.That(t, pid.integralGain, test.ShouldEqual, .03)

	pid.apply(nil)
	test.That(t, pid.proportionalGain, test.ShouldEqual, .01)

	// a zero gain keeps its default
	pid.apply(&PIDConfig{P: .02})
	test.That(t, pid.proportionalGain, test.ShouldEqual, .02)
	test.That(t, pid.integralGain, test.ShouldEqual, .03)

	cfg := Config{LengthMM: 1, WidthMM: 1, AngularPID: &PIDConfig{P: -1}}
	_, _, err := cfg.Validate("boat")
	test.That(t, err, test.ShouldNotBeNil)
}

// A twin-stern boat asked for full ahead and a hard turn can't do both. It
// should give up some speed to keep steering, not hold full ahead.
func TestComputePowerKeepsSteeringAtFullThrottle(t *testing.T) {
	cfg := Config{Motors: []MotorConfig{
		{Name: "port", XOffsetMM: -230, YOffsetMM: -450, Weight: 1},
		{Name: "starboard", XOffsetMM: 230, YOffsetMM: -450, Weight: 1},
	}, LengthMM: 1016, WidthMM: 610}

	// full ahead, hard to port (counter-clockwise): starboard stays on, port
	// backs right off
	p, err := cfg.ComputePower(r3.Vector{Y: 1}, r3.Vector{Z: 1})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, p[1], test.ShouldAlmostEqual, 1, .01)
	test.That(t, p[0], test.ShouldAlmostEqual, 0, .01)

	// goals the motors can meet are met exactly
	p, err = cfg.ComputePower(r3.Vector{Y: .5}, r3.Vector{Z: -.25})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, p[0], test.ShouldAlmostEqual, .75, .01)
	test.That(t, p[1], test.ShouldAlmostEqual, .25, .01)
}
