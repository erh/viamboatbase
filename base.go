package viamboatbase

import (
	"context"
	"errors"
	"math"
	"sync"
	"time"

	"github.com/golang/geo/r3"
	"go.uber.org/multierr"
	"go.viam.com/utils"

	"go.viam.com/rdk/components/base"
	"go.viam.com/rdk/components/motor"
	"go.viam.com/rdk/components/movementsensor"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/operation"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"
	rdkutils "go.viam.com/rdk/utils"
)

var Model = Family.WithModel("boat")

// pidLoopTime is the period of the velocity/heading control loop. At 500 ms
// the turn-rate loop lagged a small boat badly enough to oscillate; the power
// solve is microseconds, so the loop can afford to run at 10 Hz.
const pidLoopTime = time.Millisecond * 100

func init() {
	boatComp := resource.Registration[base.Base, *Config]{
		Constructor: func(
			ctx context.Context, deps resource.Dependencies, conf resource.Config, logger logging.Logger,
		) (base.Base, error) {
			return createBoat(deps, conf, logger)
		},
	}
	resource.RegisterComponent(base.API, Model, boatComp)
}

func createBoat(deps resource.Dependencies, conf resource.Config, logger logging.Logger) (base.Base, error) {
	newConf, err := resource.NativeConfig[*Config](conf)
	if err != nil {
		return nil, err
	}

	theBoat := &boat{
		Named:  conf.ResourceName().AsNamed(),
		cfg:    newConf,
		opMgr:  operation.NewSingleOperationManager(),
		logger: logger,
	}

	theBoat.state.angularPID.setAngularDefaults()
	theBoat.state.angularPID.apply(newConf.AngularPID)
	theBoat.state.linearPID.setDefaults()
	theBoat.state.linearPID.apply(newConf.LinearPID)

	for _, mc := range newConf.Motors {
		m, err := motor.FromDependencies(deps, mc.Name)
		if err != nil {
			return nil, err
		}
		theBoat.motors = append(theBoat.motors, m)
	}

	if newConf.MovementSensor != "" {
		var err error
		theBoat.movementSensor, err = movementsensor.FromDependencies(deps, newConf.MovementSensor)
		if err != nil {
			return nil, err
		}
	}
	return theBoat, nil
}

type controlMode int

const (
	controlNone     controlMode = 0
	controlVelocity             = 1
	controlHeading              = 2
)

type boatState struct {
	threadStarted bool
	controlState  controlMode

	angularPID, linearPID                   pidState
	velocityLinearGoal, velocityAngularGoal r3.Vector

	compassGoal  float64
	spinVelocity float64

	// generation is bumped by Stop and SetPower, so a control-loop pass that
	// was already computing when they ran doesn't power the motors afterwards.
	generation int
}

type boat struct {
	resource.Named
	resource.AlwaysRebuild

	cfg            *Config
	motors         []motor.Motor
	movementSensor movementsensor.MovementSensor

	opMgr *operation.SingleOperationManager

	// Used only by the control loop goroutine: whether the movement sensor
	// reports angular velocity (re-checked every propertiesRefreshInterval),
	// and the compass-derived turn rate that stands in when it doesn't.
	angularVelocitySupported bool
	propertiesCheckedAt      time.Time
	compassRate              compassTurnRate

	state      boatState
	stateMutex sync.Mutex

	cancel    context.CancelFunc
	waitGroup sync.WaitGroup

	logger logging.Logger
}

func (b *boat) MoveStraight(ctx context.Context, distanceMm int, mmPerSec float64, extra map[string]interface{}) error {
	if distanceMm < 0 {
		mmPerSec *= -1
		distanceMm *= -1
	}
	err := b.SetVelocity(ctx, r3.Vector{Y: mmPerSec}, r3.Vector{}, extra)
	if err != nil {
		return err
	}
	if mmPerSec == 0 {
		return b.Stop(ctx, nil)
	}
	s := time.Duration(float64(time.Second) * float64(distanceMm) / math.Abs(mmPerSec))
	utils.SelectContextOrWait(ctx, s)
	return b.Stop(ctx, nil)
}

func (b *boat) Spin(ctx context.Context, angleDeg, degsPerSec float64, extra map[string]interface{}) error {
	if b.movementSensor == nil {
		return errors.New("no movementSensor")
	}

	compass, err := b.movementSensor.CompassHeading(ctx, nil)
	if err != nil {
		return err
	}

	// A positive angle is counter-clockwise (to port), which lowers the
	// compass heading.
	goal := normalizeHeading(compass - angleDeg)

	b.logger.Infof("Spin angleDeg: %v degsPerSec: %v compass: %v goal: %v", angleDeg, degsPerSec, compass, goal)
	_, done := b.opMgr.New(ctx)
	defer done()

	b.stateMutex.Lock()

	b.state.controlState = controlHeading
	b.state.compassGoal = goal
	b.state.velocityLinearGoal = r3.Vector{}
	b.state.spinVelocity = math.Abs(degsPerSec)
	b.state.velocityAngularGoal = r3.Vector{0, 0, 0}

	err = b.startVelocityThreadInLock()

	b.stateMutex.Unlock()

	if err != nil {
		return err
	}

	return b.opMgr.WaitForSuccess(ctx, time.Second, func(ctx context.Context) (bool, error) {
		compass, err := b.movementSensor.CompassHeading(ctx, nil)
		if err != nil {
			return false, err
		}

		return rdkutils.AngleDiffDeg(goal, compass) < 1, nil
	})
}

func (b *boat) startVelocityThreadInLock() error {
	if b.state.threadStarted {
		return nil
	}

	if b.movementSensor == nil {
		return errors.New("no movementSensor")
	}

	var ctx context.Context
	ctx, b.cancel = context.WithCancel(context.Background())

	b.waitGroup.Add(1)
	go func() {
		defer b.waitGroup.Done()

		for {
			// Exit on the context itself, not on the error a pass returns.
			// A sensor call made after cancellation fails with a gRPC
			// "Canceled" status, which is not context.Canceled, so checking
			// the error alone left this loop spinning forever: Close never
			// returned, the module never let go of the base, and the next
			// build failed with "resource already exists".
			if !utils.SelectContextOrWait(ctx, pidLoopTime) {
				return
			}
			err := b.velocityThreadLoop(ctx)
			if ctx.Err() != nil {
				return
			}
			if err != nil {
				b.logger.Warn(err)
			}
		}
	}()
	b.state.threadStarted = true
	return nil
}

func (b *boat) velocityThreadLoop(ctx context.Context) error {
	// TODO(erh) optimize how we get all sensor stuff

	av, err := b.movementSensor.AngularVelocity(ctx, make(map[string]interface{}))
	if err != nil {
		return err
	}

	lv, err := b.movementSensor.LinearVelocity(ctx, make(map[string]interface{}))
	if err != nil {
		return err
	}

	heading, err := b.movementSensor.CompassHeading(ctx, nil)
	if err != nil {
		return err
	}

	av = b.turnRate(ctx, time.Now(), av, heading)

	// ------

	b.stateMutex.Lock()
	if b.state.controlState == controlNone {
		b.stateMutex.Unlock()
		return nil
	}

	var linear, angular r3.Vector
	generation := b.state.generation

	if b.state.controlState == controlVelocity {
		linear, angular = computeNextPower(&b.state, lv, av, b.logger)
	} else if b.state.controlState == controlHeading {
		updateVelocityGoalForHeading(&b.state, heading)
		b.logger.Debugf("heading control compass: %v goal: %v angular z: %v", heading, b.state.compassGoal, b.state.velocityAngularGoal.Z)
		linear, angular = computeNextPower(&b.state, lv, av, b.logger)
	}

	b.stateMutex.Unlock()

	power, err := b.cfg.ComputePower(linear, angular)
	if err != nil {
		return err
	}

	// Hold the lock while powering the motors so Stop can't land in between
	// and then be overridden by this pass.
	b.stateMutex.Lock()
	defer b.stateMutex.Unlock()
	if b.state.generation != generation || b.state.controlState == controlNone {
		return nil
	}
	return b.setMotorPowers(ctx, power)
}

// turnRate is the angular velocity the turn-rate PID should work from: the
// movement sensor's own when it reports one, otherwise an estimate from how
// the compass heading is changing. The estimate is kept warm either way, so
// it is ready the moment it is needed.
func (b *boat) turnRate(
	ctx context.Context, now time.Time, reported spatialmath.AngularVelocity, heading float64,
) spatialmath.AngularVelocity {
	estimate := b.compassRate.add(now, heading)

	if b.propertiesCheckedAt.IsZero() || now.Sub(b.propertiesCheckedAt) >= propertiesRefreshInterval {
		b.propertiesCheckedAt = now
		props, err := b.movementSensor.Properties(ctx, nil)
		supported := err == nil && props != nil && props.AngularVelocitySupported
		b.angularVelocitySupported = supported
		if !supported {
			b.logger.Debugf("movement sensor reports no angular velocity; estimating turn rate from the compass")
		}
	}

	if b.angularVelocitySupported {
		return reported
	}
	reported.Z = estimate
	return reported
}

// normalizeHeading wraps a compass heading into [0, 360).
func normalizeHeading(deg float64) float64 {
	deg = math.Mod(deg, 360)
	if deg < 0 {
		deg += 360
	}
	return deg
}

// updateVelocityGoalForHeading sets the turn rate that brings heading onto the
// compass goal the short way. Positive Z is counter-clockwise, which lowers
// the heading.
func updateVelocityGoalForHeading(state *boatState, heading float64) {
	diff := normalizeHeading(heading - state.compassGoal)
	if diff > 180 {
		diff -= 360
	}
	if diff < -5 {
		state.velocityAngularGoal.Z = -1 * state.spinVelocity
	} else if diff > 5 {
		state.velocityAngularGoal.Z = state.spinVelocity
	} else if diff < -1 {
		state.velocityAngularGoal.Z = (diff * -1 / 5) * state.spinVelocity
	} else if diff > 1 {
		state.velocityAngularGoal.Z = (diff / 5) * state.spinVelocity
	} else {
		state.velocityAngularGoal.Z = 0
	}
}

func computeNextPower(
	state *boatState,
	linearVelocity r3.Vector,
	angularVelocity spatialmath.AngularVelocity,
	logger logging.Logger) (r3.Vector, r3.Vector) {

	// The velocity goal is in mm/s (base API); the movement sensor reports m/s.
	return r3.Vector{0, state.linearPID.Control(state.velocityLinearGoal.Y/1000, linearVelocity.Y, pidLoopTime), 0},
		r3.Vector{0, 0, state.angularPID.Control(state.velocityAngularGoal.Z, angularVelocity.Z, pidLoopTime)}
}

func (b *boat) SetVelocity(ctx context.Context, linear, angular r3.Vector, extra map[string]interface{}) error {
	b.logger.Debugf("SetVelocity %v %v", linear, angular)
	_, done := b.opMgr.New(ctx)
	defer done()

	b.stateMutex.Lock()
	defer b.stateMutex.Unlock()

	err := b.startVelocityThreadInLock()
	if err != nil {
		return err
	}

	b.state.controlState = controlVelocity
	b.state.velocityLinearGoal = linear
	b.state.velocityAngularGoal = angular

	return nil
}

func (b *boat) SetPower(ctx context.Context, linear, angular r3.Vector, extra map[string]interface{}) error {
	b.logger.Debugf("SetPower %v %v", linear, angular)
	ctx, done := b.opMgr.New(ctx)
	defer done()

	b.stateMutex.Lock()
	b.stopControlInLock()
	b.stateMutex.Unlock()

	return b.setPowerInternal(ctx, linear, angular)
}

func (b *boat) setPowerInternal(ctx context.Context, linear, angular r3.Vector) error {
	power, err := b.cfg.ComputePower(linear, angular)
	if err != nil {
		return err
	}

	for idx, p := range power {
		err := b.motors[idx].SetPower(ctx, p, nil)
		if err != nil {
			return multierr.Combine(b.Stop(ctx, nil), err)
		}
		if ctx.Err() != nil {
			return ctx.Err()
		}
	}

	return nil
}

// setMotorPowers powers the motors from the control loop. The caller holds
// stateMutex, so on failure the motors are stopped directly rather than
// through Stop.
func (b *boat) setMotorPowers(ctx context.Context, power []float64) error {
	for idx, p := range power {
		if err := b.motors[idx].SetPower(ctx, p, nil); err != nil {
			b.stopControlInLock()
			for _, m := range b.motors {
				err = multierr.Combine(err, m.Stop(ctx, nil))
			}
			return err
		}
	}
	return nil
}

// stopControlInLock takes the control loop off the motors and forgets what the
// PIDs had built up, so the next SetVelocity or Spin starts clean.
func (b *boat) stopControlInLock() {
	b.state.controlState = controlNone
	b.state.generation++
	b.state.velocityLinearGoal = r3.Vector{}
	b.state.velocityAngularGoal = r3.Vector{}
	b.state.angularPID.reset()
	b.state.linearPID.reset()
}

func (b *boat) Stop(ctx context.Context, extra map[string]interface{}) error {
	// Take the control loop off the motors first: zeroing the goals alone
	// leaves it running, and it would power the motors again on its next pass
	// (from the PIDs' built-up integral, or from a Spin's heading goal).
	b.stateMutex.Lock()
	b.stopControlInLock()
	b.stateMutex.Unlock()

	b.opMgr.CancelRunning(ctx)
	var err error
	for _, m := range b.motors {
		err = multierr.Combine(m.Stop(ctx, nil), err)
	}
	return err
}

func (b *boat) Properties(ctx context.Context, extra map[string]interface{}) (base.Properties, error) {
	return base.Properties{
		WidthMeters: b.cfg.WidthMM / 1000,
	}, nil
}

func (b *boat) Geometries(ctx context.Context, extra map[string]interface{}) ([]spatialmath.Geometry, error) {
	return nil, nil
}

func (b *boat) IsMoving(ctx context.Context) (bool, error) {
	for _, m := range b.motors {
		isMoving, _, err := m.IsPowered(ctx, nil)
		if err != nil {
			return false, err
		}
		if isMoving {
			return true, err
		}
	}
	return false, nil
}

func (b *boat) Close(ctx context.Context) error {
	if b.cancel != nil {
		b.cancel()
		b.cancel = nil
		b.waitGroup.Wait()
	}
	return b.Stop(ctx, nil)
}
