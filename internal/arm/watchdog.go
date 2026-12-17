package arm

// Mode is what the arm is doing.
type Mode int

const (
	Halted Mode = iota
	Idle
	Moving
)

func (m Mode) String() string { return [...]string{"halted", "idle", "moving"}[m] }

// Reason says why the arm is halted.
type Reason string

const (
	NoReason      Reason = ""
	Startup       Reason = "startup"
	Operator      Reason = "operator"
	ServoReset    Reason = "servo_reset"
	BusTimeout    Reason = "bus_timeout"
	ClientStalled Reason = "client_stalled"
)

// Observation is what one control cycle saw.
type Observation struct {
	Missing      []bool // per joint: no valid answer this cycle
	TorqueLost   bool   // a joint that answered has torque off
	LeaseExpired bool
}

// Watchdog turns observations into a latched halt. It has no clock and does no
// I/O. Once tripped, only Reset releases it, and the first reason is kept.
type Watchdog struct {
	maxMissed int
	missed    []int
	reason    Reason
}

// NewWatchdog starts tripped with Startup, so an arm never moves before an
// explicit clear. maxMissed cycles in a row without a valid answer from the
// same joint is a bus timeout; fewer is noise.
func NewWatchdog(joints, maxMissed int) *Watchdog {
	return &Watchdog{maxMissed: maxMissed, missed: make([]int, joints), reason: Startup}
}

func (w *Watchdog) Reason() Reason { return w.reason }

// Trip latches r unless something latched before.
func (w *Watchdog) Trip(r Reason) {
	if w.reason == NoReason {
		w.reason = r
	}
}

func (w *Watchdog) Observe(o Observation) Reason {
	timeout := false
	for i, m := range o.Missing {
		if !m {
			w.missed[i] = 0
			continue
		}
		w.missed[i]++
		timeout = timeout || w.missed[i] >= w.maxMissed
	}
	switch {
	case o.TorqueLost:
		w.Trip(ServoReset)
	case timeout:
		w.Trip(BusTimeout)
	case o.LeaseExpired:
		w.Trip(ClientStalled)
	}
	return w.reason
}

func (w *Watchdog) Reset() {
	w.reason = NoReason
	clear(w.missed)
}
