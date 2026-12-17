package arm

import (
	"errors"
	"fmt"
	"math"
	"time"
)

// Limits apply to every joint. Angles are radians from the centre position.
type Limits struct {
	MaxAngle float64
	MaxSpeed float64 // rad/s
	MaxAccel float64 // rad/s^2
}

func DefaultLimits() Limits { return Limits{MaxAngle: 2.6, MaxSpeed: 1.5, MaxAccel: 4} }

var ErrLimits = errors.New("arm: target outside limits")

// Trajectory is a minimum-jerk move. All joints share one duration, so they
// start and stop together.
type Trajectory struct {
	from, to []float64
	dur      time.Duration
}

// Peak speed and acceleration of s(x) = 10x^3 - 15x^4 + 6x^5 on [0,1].
var (
	peakSpeed = 15.0 / 8
	peakAccel = 10 / math.Sqrt(3)
)

// Plan picks the shortest duration that keeps every joint inside the limits.
func Plan(from, to []float64, l Limits) (*Trajectory, error) {
	if len(from) != len(to) {
		return nil, fmt.Errorf("%w: %d targets for %d joints", ErrLimits, len(to), len(from))
	}
	var sec float64
	for i := range to {
		// Written so that NaN is refused too.
		if !(math.Abs(to[i]) <= l.MaxAngle) {
			return nil, fmt.Errorf("%w: joint %d to %.3f rad, limit %.3f", ErrLimits, i+1, to[i], l.MaxAngle)
		}
		d := math.Abs(to[i] - from[i])
		sec = max(sec, peakSpeed*d/l.MaxSpeed, math.Sqrt(peakAccel*d/l.MaxAccel))
	}
	return &Trajectory{
		from: append([]float64(nil), from...),
		to:   append([]float64(nil), to...),
		dur:  time.Duration(math.Ceil(sec * 1e9)),
	}, nil
}

func (t *Trajectory) Duration() time.Duration { return t.dur }

// At writes the setpoint for time el into dst and reports whether the move is over.
func (t *Trajectory) At(el time.Duration, dst []float64) bool {
	x := 1.0
	if el < t.dur {
		x = max(0, el.Seconds()/t.dur.Seconds())
	}
	s := x * x * x * (10 + x*(-15+6*x))
	for i := range dst {
		dst[i] = t.from[i] + s*(t.to[i]-t.from[i])
	}
	return el >= t.dur
}
