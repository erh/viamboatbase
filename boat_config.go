package viamboatbase

import (
	"fmt"
	"math"

	"github.com/golang/geo/r3"
	"gonum.org/v1/gonum/mat"

	"go.viam.com/utils"
)

type Config struct {
	Motors         []MotorConfig
	LengthMM       float64 `json:"length_mm"`
	WidthMM        float64 `json:"width_mm"`
	MovementSensor string  `json:"movement_sensor"`

	// AngularPID and LinearPID override the default gains of the loops that
	// SetVelocity and Spin run: turn rate in deg/s and forward speed in m/s,
	// each producing a power in [-1, 1]. A gain left at zero keeps its default.
	AngularPID *PIDConfig `json:"angular_pid,omitempty"`
	LinearPID  *PIDConfig `json:"linear_pid,omitempty"`
}

// PIDConfig is a set of PID gains.
type PIDConfig struct {
	P float64 `json:"p"`
	I float64 `json:"i"`
	D float64 `json:"d"`
}

func (cfg *Config) Validate(path string) ([]string, []string, error) {
	if cfg.WidthMM <= 0 {
		return nil, nil, utils.NewConfigValidationFieldRequiredError(path, "width_mm")
	}

	if cfg.LengthMM <= 0 {
		return nil, nil, utils.NewConfigValidationFieldRequiredError(path, "length_mm")
	}

	for name, pid := range map[string]*PIDConfig{"angular_pid": cfg.AngularPID, "linear_pid": cfg.LinearPID} {
		if pid != nil && (pid.P < 0 || pid.I < 0 || pid.D < 0) {
			return nil, nil, fmt.Errorf("%s: %s gains must not be negative", path, name)
		}
	}

	var deps []string

	if cfg.MovementSensor != "" {
		deps = append(deps, cfg.MovementSensor)
	}

	for _, m := range cfg.Motors {
		deps = append(deps, m.Name)
	}

	return deps, nil, nil
}

func (cfg *Config) maxWeights() motorWeights {
	var max motorWeights
	for _, mc := range cfg.Motors {
		w := mc.computeWeights(math.Hypot(cfg.WidthMM, cfg.LengthMM))
		max.linearX += math.Abs(w.linearX)
		max.linearY += math.Abs(w.linearY)
		max.angular += math.Abs(w.angular)
	}
	return max
}

// examples:
//    currentVal=2 otherVal=1, currentGoal=1, otherGoal=1 = 1
//    currentVal=-2 otherVal=1, currentGoal=1, otherGoal=1 = -1

func goalScale(currentVal, otherVal, currentGoal, otherGoal float64) float64 {
	// near 0, do nothing
	if math.Abs(currentGoal) < .05 || math.Abs(otherGoal) < .05 {
		return currentVal
	}

	ratioGoal := math.Abs(currentGoal / otherGoal)
	ratioCur := math.Abs(currentVal / otherVal)

	if ratioCur > ratioGoal {
		currentVal = otherVal * ratioGoal
	}

	return currentVal
}

func (cfg *Config) computeGoal(linear, angular r3.Vector) motorWeights {
	w := cfg.maxWeights()
	w.linearX *= linear.X
	w.linearY *= linear.Y
	w.angular *= angular.Z

	w.linearX = goalScale(w.linearX, w.linearY, linear.X, linear.Y)
	w.linearY = goalScale(w.linearY, w.linearX, linear.Y, linear.X)

	// we ignore angular as the ratios don't really make sense there

	return w
}

func (cfg *Config) weights() []motorWeights {
	res := make([]motorWeights, len(cfg.Motors))
	for idx, mc := range cfg.Motors {
		w := mc.computeWeights(math.Hypot(cfg.WidthMM, cfg.LengthMM))
		res[idx] = w
	}
	return res
}

func (cfg *Config) weightsAsMatrix() *mat.Dense {
	m := mat.NewDense(3, len(cfg.Motors), nil)

	for idx, w := range cfg.weights() {
		m.Set(0, idx, w.linearX)
		m.Set(1, idx, w.linearY)
		m.Set(2, idx, w.angular)
	}

	return m
}

func (cfg *Config) ComputePowerOutputAsMatrix(powers []float64) mat.Dense {
	if len(powers) != len(cfg.Motors) {
		panic(fmt.Errorf("powers wrong length got: %d should be: %d", len(powers), len(cfg.Motors)))
	}
	var out mat.Dense

	out.Mul(cfg.weightsAsMatrix(), mat.NewDense(len(powers), 1, powers))

	return out
}

func (cfg *Config) ComputePowerOutput(powers []float64) motorWeights {
	out := cfg.ComputePowerOutputAsMatrix(powers)

	return motorWeights{
		linearX: out.At(0, 0),
		linearY: out.At(1, 0),
		angular: out.At(2, 0),
	}
}

// returns an array of power for each motors
// forwardPercent: -1 -> 1 percent of power in which you want to move laterally
//
//	note only x & y are relevant. y is forward back, x is lateral
//
// angularPercent: -1 -> 1 percent of power you want applied to move angularly
//
//	note only z is relevant here
func (cfg *Config) ComputePower(linear, angular r3.Vector) ([]float64, error) {
	goal := cfg.computeGoal(linear, angular)

	// Solve in "fraction of what the boat can do" on each axis rather than in
	// raw weights. A motor's turning weight is small next to its thrust
	// weight, so in raw units a goal the motors can't fully meet (full ahead
	// and a turn) was settled almost entirely in favor of thrust, and the
	// boat lost its steering exactly when it was going fastest.
	max := cfg.maxWeights()
	scale := func(w motorWeights) motorWeights {
		if max.linearX > 0 {
			w.linearX /= max.linearX
		}
		if max.linearY > 0 {
			w.linearY /= max.linearY
		}
		if max.angular > 0 {
			w.angular /= max.angular
		}
		return w
	}
	weights := cfg.weights()
	for i := range weights {
		weights[i] = scale(weights[i])
	}
	return solvePowers(weights, scale(goal)), nil
}

const (
	solveMaxIterations = 5000
	// solveTolerance stops the solver once no motor's power moved by more
	// than this in an iteration.
	solveTolerance = 1e-9
)

// solvePowers finds the power in [-1, 1] for each motor whose combined thrust
// is closest (least squares) to goal. It is a small convex problem (three
// equations, one unknown per motor, box bounds), solved by projected gradient
// descent from zero. Starting from zero matters: among the power settings
// that meet the goal equally well, it lands on the one that uses the motors
// least, so motors that don't help stay off.
func solvePowers(weights []motorWeights, goal motorWeights) []float64 {
	n := len(weights)
	powers := make([]float64, n)
	if n == 0 {
		return powers
	}

	// The gradient's Lipschitz constant is the largest eigenvalue of WᵀW,
	// which the squared Frobenius norm bounds from above.
	lipschitz := 0.0
	for _, w := range weights {
		lipschitz += w.linearX*w.linearX + w.linearY*w.linearY + w.angular*w.angular
	}
	if lipschitz == 0 {
		return powers
	}
	step := 1 / lipschitz

	for iter := 0; iter < solveMaxIterations; iter++ {
		// residual = W·powers - goal
		var rx, ry, ra float64
		for i, w := range weights {
			rx += w.linearX * powers[i]
			ry += w.linearY * powers[i]
			ra += w.angular * powers[i]
		}
		rx -= goal.linearX
		ry -= goal.linearY
		ra -= goal.angular

		moved := 0.0
		for i, w := range weights {
			grad := w.linearX*rx + w.linearY*ry + w.angular*ra
			next := math.Max(-1, math.Min(1, powers[i]-step*grad))
			moved = math.Max(moved, math.Abs(next-powers[i]))
			powers[i] = next
		}
		if moved < solveTolerance {
			break
		}
	}
	return powers
}
