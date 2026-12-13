package viamboatbase

import "time"

// turnRateWindow is how far back the compass turn-rate estimate looks. Long
// enough to average over a compass that updates slower than the control loop
// or reports in coarse steps, short enough to follow the boat.
const turnRateWindow = 500 * time.Millisecond

// propertiesRefreshInterval is how often the control loop re-asks the movement
// sensor whether it reports angular velocity. A sensor can start reporting it
// after the boat is already under way (the first rate-of-turn message arrives).
const propertiesRefreshInterval = 5 * time.Second

type headingSample struct {
	at      time.Time
	heading float64
}

// compassTurnRate estimates the boat's turn rate from successive compass
// headings, for movement sensors that don't report angular velocity. Without
// it the turn-rate PID sees a boat that never turns and keeps adding
// differential thrust until the boat spins.
type compassTurnRate struct {
	samples []headingSample
}

// add records a heading and returns the turn rate over the window in deg/s,
// counter-clockwise positive like the base API (so a rising compass heading,
// a turn to starboard, is negative). It returns 0 until two samples span some
// time.
func (c *compassTurnRate) add(at time.Time, heading float64) float64 {
	c.samples = append(c.samples, headingSample{at, heading})
	// keep one sample at or beyond the window's edge so the estimate spans it
	for len(c.samples) > 2 && at.Sub(c.samples[1].at) >= turnRateWindow {
		c.samples = c.samples[1:]
	}
	oldest := c.samples[0]
	dt := at.Sub(oldest.at).Seconds()
	if dt <= 0 {
		return 0
	}
	delta := normalizeHeading(heading - oldest.heading)
	if delta > 180 {
		delta -= 360
	}
	return -delta / dt
}

func (c *compassTurnRate) reset() {
	c.samples = nil
}
