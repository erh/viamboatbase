package viamboatbase

import (
	"context"
	"testing"
	"time"

	"go.viam.com/rdk/components/movementsensor"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/operation"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/test"
	"google.golang.org/grpc/codes"
	"google.golang.org/grpc/status"
)

func TestCompassTurnRate(t *testing.T) {
	start := time.Now()
	at := func(ms int) time.Time { return start.Add(time.Duration(ms) * time.Millisecond) }

	// One sample is not a rate.
	c := &compassTurnRate{}
	test.That(t, c.add(at(0), 90), test.ShouldEqual, 0)

	// Heading rising 2 degrees every 100 ms is a 20 deg/s turn to starboard:
	// clockwise, so negative.
	var rate float64
	for i := 1; i <= 10; i++ {
		rate = c.add(at(i*100), 90+float64(i)*2)
	}
	test.That(t, rate, test.ShouldAlmostEqual, -20, .001)

	// Turning to port across north: 10, 5, 0, 355... is +50 deg/s.
	c.reset()
	for i := 0; i <= 10; i++ {
		rate = c.add(at(i*100), normalizeHeading(10-float64(i)*5))
	}
	test.That(t, rate, test.ShouldAlmostEqual, 50, .001)

	// A compass that only updates every 300 ms still averages out over the
	// window instead of reading zero between updates.
	c.reset()
	heading := 0.0
	for i := 0; i <= 20; i++ {
		if i%3 == 0 {
			heading = float64(i) // 1 degree per 100 ms = 10 deg/s to starboard
		}
		rate = c.add(at(i*100), heading)
	}
	test.That(t, rate, test.ShouldBeLessThan, -5)
	test.That(t, rate, test.ShouldBeGreaterThan, -15)

	// Holding a heading reads zero once the turn has left the window.
	for i := 21; i <= 30; i++ {
		rate = c.add(at(i*100), heading)
	}
	test.That(t, rate, test.ShouldEqual, 0)

	// It keeps only about a window of history.
	test.That(t, len(c.samples), test.ShouldBeLessThan, 10)
}

// fakeMovementSensor answers only Properties; the turn-rate fallback asks
// nothing else of the sensor.
type fakeMovementSensor struct {
	movementsensor.MovementSensor
	angularVelocitySupported bool
}

func (f *fakeMovementSensor) Properties(ctx context.Context, extra map[string]interface{}) (*movementsensor.Properties, error) {
	return &movementsensor.Properties{AngularVelocitySupported: f.angularVelocitySupported}, nil
}

func TestTurnRateFallsBackToCompass(t *testing.T) {
	ctx := context.Background()
	ms := &fakeMovementSensor{}
	b := &boat{movementSensor: ms, logger: logging.NewTestLogger(t)}

	start := time.Now()
	at := func(ms int) time.Time { return start.Add(time.Duration(ms) * time.Millisecond) }

	// The sensor reports no angular velocity (zero): the compass stands in.
	var av spatialmath.AngularVelocity
	for i := 0; i <= 5; i++ {
		av = b.turnRate(ctx, at(i*100), spatialmath.AngularVelocity{}, 90-float64(i)*3)
	}
	test.That(t, av.Z, test.ShouldAlmostEqual, 30, .001)

	// Once the sensor says it reports angular velocity, its value is used,
	// after the next properties refresh.
	ms.angularVelocitySupported = true
	later := int(propertiesRefreshInterval/time.Millisecond) + 100
	av = b.turnRate(ctx, at(later), spatialmath.AngularVelocity{Z: 7}, 0)
	test.That(t, av.Z, test.ShouldEqual, 7)
}

// canceledSensor fails every read the way a sensor in another module does
// once the caller's context is canceled: with a gRPC status, not
// context.Canceled.
type canceledSensor struct {
	movementsensor.MovementSensor
}

func (canceledSensor) AngularVelocity(ctx context.Context, extra map[string]interface{}) (spatialmath.AngularVelocity, error) {
	return spatialmath.AngularVelocity{}, status.Error(codes.Canceled, "context canceled")
}

func TestCloseStopsControlLoop(t *testing.T) {
	b := &boat{
		movementSensor: canceledSensor{},
		logger:         logging.NewTestLogger(t),
		opMgr:          operation.NewSingleOperationManager(),
	}
	b.stateMutex.Lock()
	err := b.startVelocityThreadInLock()
	b.stateMutex.Unlock()
	test.That(t, err, test.ShouldBeNil)

	done := make(chan error, 1)
	go func() { done <- b.Close(context.Background()) }()
	select {
	case err := <-done:
		test.That(t, err, test.ShouldBeNil)
	case <-time.After(5 * time.Second):
		t.Fatal("Close did not return: the control loop is still running")
	}
}
