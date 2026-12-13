package viamboatbase

import (
	"encoding/json"
	"io/ioutil"
	"testing"

	"github.com/golang/geo/r3"
	"go.viam.com/test"
)

var testMotorConfig = []MotorConfig{
	{Name: "starboard-rotation", XOffsetMM: 300, YOffsetMM: 0, AngleDegrees: 0, Weight: 1},
	{Name: "port-rotation", XOffsetMM: -300, YOffsetMM: 0, AngleDegrees: 0, Weight: 1},
	{Name: "forward", XOffsetMM: 0, YOffsetMM: -300, AngleDegrees: 0, Weight: 1},
	{Name: "reverse", XOffsetMM: 0, YOffsetMM: 300, AngleDegrees: 180, Weight: 1},
	{Name: "starboard-lateral", XOffsetMM: 450, YOffsetMM: 0, AngleDegrees: 90, Weight: 1},
	{Name: "port-lateral", XOffsetMM: -450, YOffsetMM: 0, AngleDegrees: -90, Weight: 1},
}

func TestBoatConfig(t *testing.T) {
	cfg := Config{
		Motors:   testMotorConfig,
		LengthMM: 500,
		WidthMM:  500,
	}

	max := cfg.maxWeights()
	test.That(t, max.linearY, test.ShouldAlmostEqual, 4, testTheta)
	test.That(t, max.linearX, test.ShouldAlmostEqual, 2, testTheta)
	test.That(t, max.angular, test.ShouldAlmostEqual, .845, testTheta) // TODO(erh): is this right?

	g := cfg.computeGoal(r3.Vector{0, 1, 0}, r3.Vector{})
	test.That(t, g.linearY, test.ShouldAlmostEqual, 4)

	g = cfg.computeGoal(r3.Vector{1, 1, 0}, r3.Vector{})
	test.That(t, g.linearX, test.ShouldAlmostEqual, 2)
	test.That(t, g.linearY, test.ShouldAlmostEqual, 2)

	g = cfg.computeGoal(r3.Vector{.2, 1, 0}, r3.Vector{})
	test.That(t, g.linearX, test.ShouldAlmostEqual, .4)
	test.That(t, g.linearY, test.ShouldAlmostEqual, 2)

	g = cfg.computeGoal(r3.Vector{0, 1, 0}, r3.Vector{Z: .05})
	test.That(t, g.linearX, test.ShouldAlmostEqual, 0)
	test.That(t, g.linearY, test.ShouldBeGreaterThan, .9)
	test.That(t, g.angular, test.ShouldBeLessThan, .1)

	powers, err := cfg.ComputePower(r3.Vector{0, 1, 0}, r3.Vector{})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, powers[0], test.ShouldAlmostEqual, 1, testTheta)
	test.That(t, powers[1], test.ShouldAlmostEqual, 1, testTheta)
	test.That(t, powers[2], test.ShouldAlmostEqual, 1, testTheta)
	test.That(t, powers[3], test.ShouldAlmostEqual, -1, testTheta)
	test.That(t, powers[4], test.ShouldAlmostEqual, 0, testTheta)
	test.That(t, powers[5], test.ShouldAlmostEqual, 0, testTheta)

	powers, err = cfg.ComputePower(r3.Vector{0, -1, 0}, r3.Vector{})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, powers[0], test.ShouldAlmostEqual, -1, testTheta)
	test.That(t, powers[1], test.ShouldAlmostEqual, -1, testTheta)
	test.That(t, powers[2], test.ShouldAlmostEqual, -1, testTheta)
	test.That(t, powers[3], test.ShouldAlmostEqual, 1, testTheta)
	test.That(t, powers[4], test.ShouldAlmostEqual, 0, testTheta)
	test.That(t, powers[5], test.ShouldAlmostEqual, 0, testTheta)

	powers, err = cfg.ComputePower(r3.Vector{0, 0, 0}, r3.Vector{Z: 1})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, powers[0], test.ShouldAlmostEqual, 1, testTheta)
	test.That(t, powers[1], test.ShouldAlmostEqual, -1, testTheta)
	test.That(t, powers[2], test.ShouldAlmostEqual, 0, testTheta)
	test.That(t, powers[3], test.ShouldAlmostEqual, 0, testTheta)
	test.That(t, powers[4], test.ShouldAlmostEqual, 0, testTheta)
	test.That(t, powers[5], test.ShouldAlmostEqual, 0, testTheta)

	powers, err = cfg.ComputePower(r3.Vector{0, 0, 0}, r3.Vector{Z: -1})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, powers[0], test.ShouldAlmostEqual, -1, testTheta)
	test.That(t, powers[1], test.ShouldAlmostEqual, 1, testTheta)
	test.That(t, powers[2], test.ShouldAlmostEqual, 0, testTheta)
	test.That(t, powers[3], test.ShouldAlmostEqual, 0, testTheta)
	test.That(t, powers[4], test.ShouldAlmostEqual, 0, testTheta)
	test.That(t, powers[5], test.ShouldAlmostEqual, 0, testTheta)

	t.Run("matrix-base", func(t *testing.T) {
		m := cfg.ComputePowerOutputAsMatrix([]float64{0, 0, 0, 0, 0, 0})
		r, c := m.Dims()
		test.That(t, 3, test.ShouldEqual, r)
		test.That(t, 1, test.ShouldEqual, c)

		for idx, w := range cfg.weights() {
			powers := make([]float64, 6)
			powers[idx] = 1
			out := cfg.ComputePowerOutput(powers)
			test.That(t, w, test.ShouldResemble, out)
		}
	})

	l, a := r3.Vector{1, 0, 0}, r3.Vector{}
	powers, err = cfg.ComputePower(l, a)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, cfg.ComputePowerOutput(powers), weightsAlmostEqual, cfg.computeGoal(l, a))

	l, a = r3.Vector{0, 1, 0}, r3.Vector{}
	powers, err = cfg.ComputePower(l, a)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, cfg.ComputePowerOutput(powers), weightsAlmostEqual, cfg.computeGoal(l, a))

	l, a = r3.Vector{-.5, 1, 0}, r3.Vector{}
	powers, err = cfg.ComputePower(l, a)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, cfg.ComputePowerOutput(powers), weightsAlmostEqual, cfg.computeGoal(l, a))

	l, a = r3.Vector{}, r3.Vector{Z: .125}
	powers, err = cfg.ComputePower(l, a)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, cfg.ComputePowerOutput(powers), weightsAlmostEqual, cfg.computeGoal(l, a))

	l, a = r3.Vector{X: 1, Y: 1}, r3.Vector{}
	powers, err = cfg.ComputePower(l, a)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, cfg.ComputePowerOutput(powers), weightsAlmostEqual, cfg.computeGoal(l, a))
	test.That(t, powers[0]+powers[1]+powers[2]+-1*powers[3], test.ShouldAlmostEqual, powers[4]+-1*powers[5], .01)

	l, a = r3.Vector{X: .2, Y: 1}, r3.Vector{}
	powers, err = cfg.ComputePower(l, a)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, cfg.ComputePowerOutput(powers), weightsAlmostEqual, cfg.computeGoal(l, a))

	l, a = r3.Vector{X: -1, Y: -1}, r3.Vector{}
	powers, err = cfg.ComputePower(l, a)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, cfg.ComputePowerOutput(powers), weightsAlmostEqual, cfg.computeGoal(l, a))
	test.That(t, powers[0]+powers[1]+powers[2]+-1*powers[3], test.ShouldAlmostEqual, powers[4]+-1*powers[5], .01)

	l, a = r3.Vector{X: -.9, Y: -.9}, r3.Vector{}
	powers, err = cfg.ComputePower(l, a)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, cfg.ComputePowerOutput(powers), weightsAlmostEqual, cfg.computeGoal(l, a))
	test.That(t, powers[0]+powers[1]+powers[2]+-1*powers[3], test.ShouldAlmostEqual, powers[4]+-1*powers[5], .01)

	l, a = r3.Vector{X: 0, Y: 1}, r3.Vector{Z: .05}
	powers, err = cfg.ComputePower(l, a)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, powers[4]+powers[5], test.ShouldAlmostEqual, 0, .0001)
	test.That(t, powers[0]+powers[1]+powers[2]+-1*powers[3], test.ShouldBeGreaterThan, 3.5)
}

func weightsAlmostEqual(actual interface{}, expected ...interface{}) string {
	a := actual.(motorWeights)
	e := expected[0].(motorWeights)

	if s := test.ShouldAlmostEqual(a.linearX, e.linearX, testTheta); s != "" {
		return "x: " + s
	}

	if s := test.ShouldAlmostEqual(a.linearY, e.linearY, testTheta); s != "" {
		return "y: " + s
	}

	if s := test.ShouldAlmostEqual(a.angular, e.angular, testTheta); s != "" {
		return "angular: " + s
	}

	return ""
}

func BenchmarkComputePower(b *testing.B) {
	cfg := Config{
		Motors:   testMotorConfig,
		LengthMM: 500,
		WidthMM:  500,
	}

	b.ResetTimer()

	for n := 0; n < b.N; n++ {
		cfg.ComputePower(r3.Vector{0, 1, 0}, r3.Vector{})
	}
}

func TestRoboat4(t *testing.T) {
	file, err := ioutil.ReadFile("examples/roboat4.json")
	test.That(t, err, test.ShouldBeNil)

	config := Config{}

	err = json.Unmarshal([]byte(file), &config)
	test.That(t, err, test.ShouldBeNil)

	test.That(t, len(config.Motors), test.ShouldEqual, 2)

	// full throttle
	powers, err := config.ComputePower(r3.Vector{0, 1, 0}, r3.Vector{0, 0, 0})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, len(powers), test.ShouldEqual, 2)
	test.That(t, powers[0], test.ShouldAlmostEqual, 1, testTheta)
	test.That(t, powers[1], test.ShouldAlmostEqual, 1, testTheta)

	// spin: positive angular Z is counter-clockwise (to port), so the
	// starboard motor pushes forward and the port motor reverses.
	powers, err = config.ComputePower(r3.Vector{0, 0, 0}, r3.Vector{0, 0, 1})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, len(powers), test.ShouldEqual, 2)
	test.That(t, powers[0], test.ShouldAlmostEqual, -1, .02)
	test.That(t, powers[1], test.ShouldAlmostEqual, 1, .02)

}
