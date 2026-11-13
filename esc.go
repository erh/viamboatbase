package viamboatbase

import (
	"context"
	"errors"
	"fmt"
	"math"
	"sync"

	"go.viam.com/utils"

	"go.viam.com/rdk/components/board"
	"go.viam.com/rdk/components/motor"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/resource"
)

// ESCModel is an RC-style brushless ESC driven over a board PWM pin, controlled
// with servo-style pulses (neutral in the middle, full reverse/forward at the ends).
var ESCModel = Family.WithModel("esc")

const (
	defaultPWMFrequencyHz = 50   // Hz
	defaultMinPulseUs     = 1000 // µs, full reverse
	defaultMaxPulseUs     = 2000 // µs, full forward
)

func init() {
	resource.RegisterComponent(motor.API, ESCModel, resource.Registration[motor.Motor, *ESCConfig]{
		Constructor: func(
			ctx context.Context, deps resource.Dependencies, conf resource.Config, logger logging.Logger,
		) (motor.Motor, error) {
			return newESC(ctx, deps, conf, logger)
		},
	})
}

// ESCConfig configures an ESC motor. The pulse widths are in microseconds and
// follow the standard RC convention: ~1000 full reverse, ~1500 neutral, ~2000
// full forward. A one-directional ESC can be modeled by setting neutral equal to
// the minimum pulse.
type ESCConfig struct {
	Board          string  `json:"board"`
	Pin            string  `json:"pin"`
	PWMFrequencyHz uint    `json:"pwm_frequency_hz"`
	MinPulseUs     float64 `json:"min_pulse_us"`
	MaxPulseUs     float64 `json:"max_pulse_us"`
	NeutralPulseUs float64 `json:"neutral_pulse_us"`
}

func (cfg *ESCConfig) pwmFrequencyHz() uint {
	if cfg.PWMFrequencyHz == 0 {
		return defaultPWMFrequencyHz
	}
	return cfg.PWMFrequencyHz
}

func (cfg *ESCConfig) minPulseUs() float64 {
	if cfg.MinPulseUs == 0 {
		return defaultMinPulseUs
	}
	return cfg.MinPulseUs
}

func (cfg *ESCConfig) maxPulseUs() float64 {
	if cfg.MaxPulseUs == 0 {
		return defaultMaxPulseUs
	}
	return cfg.MaxPulseUs
}

func (cfg *ESCConfig) neutralPulseUs() float64 {
	if cfg.NeutralPulseUs == 0 {
		return (cfg.minPulseUs() + cfg.maxPulseUs()) / 2
	}
	return cfg.NeutralPulseUs
}

func (cfg *ESCConfig) Validate(path string) ([]string, []string, error) {
	if cfg.Board == "" {
		return nil, nil, utils.NewConfigValidationFieldRequiredError(path, "board")
	}
	if cfg.Pin == "" {
		return nil, nil, utils.NewConfigValidationFieldRequiredError(path, "pin")
	}
	if cfg.minPulseUs() >= cfg.maxPulseUs() {
		return nil, nil, fmt.Errorf("%s: min_pulse_us (%v) must be less than max_pulse_us (%v)",
			path, cfg.minPulseUs(), cfg.maxPulseUs())
	}
	n := cfg.neutralPulseUs()
	if n < cfg.minPulseUs() || n > cfg.maxPulseUs() {
		return nil, nil, fmt.Errorf("%s: neutral_pulse_us (%v) must be between min_pulse_us (%v) and max_pulse_us (%v)",
			path, n, cfg.minPulseUs(), cfg.maxPulseUs())
	}
	return []string{cfg.Board}, nil, nil
}

type esc struct {
	resource.Named
	resource.AlwaysRebuild

	pin                     board.GPIOPin
	freqHz                  uint
	minUs, maxUs, neutralUs float64

	logger logging.Logger

	mu    sync.Mutex
	power float64
}

func newESC(ctx context.Context, deps resource.Dependencies, conf resource.Config, logger logging.Logger) (motor.Motor, error) {
	newConf, err := resource.NativeConfig[*ESCConfig](conf)
	if err != nil {
		return nil, err
	}

	b, err := board.FromProvider(deps, newConf.Board)
	if err != nil {
		return nil, err
	}

	pin, err := b.GPIOPinByName(newConf.Pin)
	if err != nil {
		return nil, err
	}

	m := &esc{
		Named:     conf.ResourceName().AsNamed(),
		pin:       pin,
		freqHz:    newConf.pwmFrequencyHz(),
		minUs:     newConf.minPulseUs(),
		maxUs:     newConf.maxPulseUs(),
		neutralUs: newConf.neutralPulseUs(),
		logger:    logger,
	}

	if err := pin.SetPWMFreq(ctx, m.freqHz, nil); err != nil {
		return nil, err
	}

	// Arm the ESC by holding neutral.
	if err := m.SetPower(ctx, 0, nil); err != nil {
		return nil, err
	}

	return m, nil
}

// pulseUsToDutyCycle converts a pulse width in microseconds to a duty cycle
// fraction for the configured PWM frequency.
func (m *esc) pulseUsToDutyCycle(pulseUs float64) float64 {
	return pulseUs * float64(m.freqHz) / 1e6
}

// powerToPulseUs maps a power percent in [-1, 1] to a pulse width, where 0 is
// neutral and +/-1 reach the max/min pulse.
func (m *esc) powerToPulseUs(power float64) float64 {
	power = math.Max(-1, math.Min(1, power))
	if power >= 0 {
		return m.neutralUs + power*(m.maxUs-m.neutralUs)
	}
	return m.neutralUs + power*(m.neutralUs-m.minUs)
}

func (m *esc) SetPower(ctx context.Context, powerPct float64, extra map[string]interface{}) error {
	powerPct = math.Max(-1, math.Min(1, powerPct))
	duty := m.pulseUsToDutyCycle(m.powerToPulseUs(powerPct))
	m.logger.Debugf("esc SetPower %.2f -> duty %.5f", powerPct, duty)
	if err := m.pin.SetPWM(ctx, duty, nil); err != nil {
		return err
	}
	m.mu.Lock()
	m.power = powerPct
	m.mu.Unlock()
	return nil
}

func (m *esc) Stop(ctx context.Context, extra map[string]interface{}) error {
	return m.SetPower(ctx, 0, nil)
}

func (m *esc) IsPowered(ctx context.Context, extra map[string]interface{}) (bool, float64, error) {
	m.mu.Lock()
	defer m.mu.Unlock()
	return m.power != 0, math.Abs(m.power), nil
}

func (m *esc) IsMoving(ctx context.Context) (bool, error) {
	m.mu.Lock()
	defer m.mu.Unlock()
	return m.power != 0, nil
}

func (m *esc) Properties(ctx context.Context, extra map[string]interface{}) (motor.Properties, error) {
	return motor.Properties{PositionReporting: false}, nil
}

var errUnsupported = errors.New("esc motor is open-loop and does not support position-based control")

func (m *esc) GoFor(ctx context.Context, rpm, revolutions float64, extra map[string]interface{}) error {
	return errUnsupported
}

func (m *esc) GoTo(ctx context.Context, rpm, positionRevolutions float64, extra map[string]interface{}) error {
	return errUnsupported
}

func (m *esc) SetRPM(ctx context.Context, rpm float64, extra map[string]interface{}) error {
	return errUnsupported
}

func (m *esc) ResetZeroPosition(ctx context.Context, offset float64, extra map[string]interface{}) error {
	return errUnsupported
}

func (m *esc) Position(ctx context.Context, extra map[string]interface{}) (float64, error) {
	return 0, errUnsupported
}

func (m *esc) Close(ctx context.Context) error {
	return m.Stop(ctx, nil)
}
