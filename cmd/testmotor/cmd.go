// Command testmotor connects to a Viam machine and exercises a single motor
// through a neutral -> forward -> neutral -> reverse -> stop sequence. It is a
// convenience harness for bench-testing an ESC thruster (see the erh:motor:esc
// model in this module) without editing and rebuilding a one-off program.
//
// Authentication reuses the Viam CLI's cached login token, so run `viam login`
// first. No API keys needed.
package main

import (
	"context"
	"errors"
	"flag"
	"fmt"
	"os"
	"time"

	"github.com/erh/vmodutils"

	"go.viam.com/rdk/components/motor"
	"go.viam.com/rdk/logging"
)

func main() {
	if err := realMain(); err != nil {
		fmt.Fprintln(os.Stderr, "error:", err)
		os.Exit(1)
	}
}

func realMain() error {
	host := flag.String("host", "", "machine address, e.g. my-machine.abc123.viam.cloud (required)")
	motorName := flag.String("motor", "", "name of the motor to test (required)")
	power := flag.Float64("power", 0.5, "power fraction to drive, 0-1")
	dwell := flag.Duration("dwell", 3*time.Second, "time to hold each forward/reverse phase")
	armTime := flag.Duration("arm", 5*time.Second, "time to hold neutral to arm the ESC before driving")
	flag.Parse()

	switch {
	case *host == "":
		return errors.New("--host is required")
	case *motorName == "":
		return errors.New("--motor is required")
	}

	ctx := context.Background()
	logger := logging.NewLogger("testmotor")

	machine, err := vmodutils.ConnectToHostFromCLIToken(ctx, *host, logger)
	if err != nil {
		return fmt.Errorf("connecting to %s: %w", *host, err)
	}
	defer machine.Close(ctx)

	m, err := motor.FromProvider(machine, *motorName)
	if err != nil {
		return fmt.Errorf("getting motor %q: %w", *motorName, err)
	}

	// Always return to a stopped/neutral state on exit.
	defer func() {
		if err := m.Stop(context.Background(), nil); err != nil {
			logger.Errorw("failed to stop motor on exit", "error", err)
		}
	}()

	run := func(label string, p float64, hold time.Duration) error {
		logger.Infof("%s: power %.2f for %s", label, p, hold)
		if err := m.SetPower(ctx, p, nil); err != nil {
			return fmt.Errorf("%s: %w", label, err)
		}
		time.Sleep(hold)
		return nil
	}

	if err := run("neutral / arm", 0, *armTime); err != nil {
		return err
	}
	if err := run("forward", *power, *dwell); err != nil {
		return err
	}
	if err := run("neutral", 0, *dwell); err != nil {
		return err
	}
	if err := run("reverse", -*power, *dwell); err != nil {
		return err
	}
	logger.Info("neutral / stop")
	return m.Stop(ctx, nil)
}
