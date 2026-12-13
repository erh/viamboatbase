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
	state.angularPID.setDefaults()
	state.linearPID.setDefaults()

	_, a := computeNextPower(
		state,
		r3.Vector{},
		spatialmath.AngularVelocity{},
		nil,
	)
	test.That(t, a.Z, test.ShouldAlmostEqual, .588, .01)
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
