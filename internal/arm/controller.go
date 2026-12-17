// Package arm runs the control loop: read every joint, decide, write every goal.
package arm

import (
	"context"
	"errors"
	"fmt"
	"math"
	"sync"
	"time"

	"github.com/pritichaudhariii/armature/internal/clock"
	"github.com/pritichaudhariii/armature/internal/servo"
)

// IOMode selects how a cycle talks to the joints.
type IOMode string

const (
	PerJoint IOMode = "per-joint" // one exchange per joint for reads and for writes
	Sync     IOMode = "sync"      // one sync-read and one sync-write
)

type Config struct {
	IDs       []byte
	IO        IOMode
	Period    time.Duration
	Limits    Limits
	MaxMissed int
	// DisableWatchdog keeps the unprotected loop runnable for comparison: it
	// ignores lost torque, missing answers and expired leases.
	DisableWatchdog bool
}

func DefaultConfig() Config {
	return Config{IDs: []byte{1, 2, 3, 4, 5, 6}, IO: Sync, Period: 10 * time.Millisecond,
		Limits: DefaultLimits(), MaxMissed: 3}
}

var (
	ErrHalted   = errors.New("arm: halted, clear the fault first")
	ErrBusy     = errors.New("arm: already moving")
	ErrNotReady = errors.New("arm: cannot clear")
)

type JointState struct {
	ID       byte
	Position float64
	Goal     float64
	TorqueOn bool
	Fresh    bool
}

// Snapshot is the state at the end of a cycle.
type Snapshot struct {
	Cycle    uint64
	Mode     Mode
	Reason   Reason
	Joints   []JointState
	Overruns uint64 // cycles that finished after their deadline
	BusErrs  uint64
	LastIO   time.Duration
}

// Controller owns the bus. Step and Run belong to one goroutine; every other
// method may be called from any goroutine and never waits for bus I/O, apart
// from ClearFault, which waits for the loop's answer.
type Controller struct {
	cfg Config
	m   *servo.Master
	clk clock.Clock

	// Loop goroutine only.
	last  []servo.State
	known []bool
	goals []uint16
	next  time.Duration

	mu       sync.Mutex
	wd       *Watchdog
	traj     *Trajectory
	started  time.Duration
	lease    time.Duration
	leaseEnd time.Duration
	hold     bool // goals already hold the halt position
	clears   []chan error
	halts    uint64 // Halt calls so far
	clearAt  uint64 // halts when the newest clear was requested
	snap     Snapshot
}

func New(cfg Config, m *servo.Master, clk clock.Clock) (*Controller, error) {
	if len(cfg.IDs) == 0 || cfg.Period <= 0 || cfg.MaxMissed < 1 {
		return nil, errors.New("arm: need joints, a period and MaxMissed >= 1")
	}
	if cfg.IO != PerJoint && cfg.IO != Sync {
		return nil, fmt.Errorf("arm: unknown io mode %q", cfg.IO)
	}
	n := len(cfg.IDs)
	return &Controller{cfg: cfg, m: m, clk: clk, wd: NewWatchdog(n, cfg.MaxMissed),
		last: make([]servo.State, n), known: make([]bool, n), goals: make([]uint16, n),
		next: clk.Now(), snap: Snapshot{Reason: Startup, Joints: make([]JointState, n)}}, nil
}

const (
	centre      = 2048
	ticksPerRad = 4096 / (2 * math.Pi)
)

func toRad(t uint16) float64 { return (float64(t) - centre) / ticksPerRad }
func toTicks(r float64) uint16 {
	return uint16(min(4095, max(0, math.Round(r*ticksPerRad+centre))))
}

// Run steps at the configured period until ctx ends.
func (c *Controller) Run(ctx context.Context) {
	for ctx.Err() == nil {
		c.Step()
	}
	c.mu.Lock()
	defer c.mu.Unlock()
	for _, ch := range c.clears {
		ch <- ctx.Err()
	}
	c.clears = nil
}

// Step runs one cycle and sleeps until the next one is due.
func (c *Controller) Step() {
	start := c.clk.Now()
	fresh, torqueLost, errs := c.read()
	clears, clearAt := c.decide(fresh, torqueLost)
	var clearErr error
	if len(clears) > 0 {
		if clearErr = c.enable(fresh); clearErr != nil {
			errs++
		}
	} else if c.allKnown() {
		// Goals are sent while halted too: a sync write is not acknowledged, so
		// repeating the hold position covers a lost one.
		errs += c.write()
	}
	c.next += c.cfg.Period
	now := c.clk.Now()
	late := now > c.next
	if late {
		c.next = now // do not burst to catch up
	}
	c.publish(fresh, errs, late, now-start, clears, clearErr, clearAt)
	c.clk.SleepUntil(c.next)
}

func (c *Controller) read() (fresh []bool, torqueLost bool, errs uint64) {
	got := map[byte]servo.State{}
	if c.cfg.IO == Sync {
		var err error
		if got, err = c.m.SyncReadState(c.cfg.IDs); err != nil {
			errs++
		}
	} else {
		for _, id := range c.cfg.IDs {
			s, err := c.m.ReadState(id)
			if err != nil {
				errs++
				continue
			}
			got[id] = s
		}
	}
	fresh = make([]bool, len(c.cfg.IDs))
	for i, id := range c.cfg.IDs {
		s, ok := got[id]
		if fresh[i] = ok; ok {
			c.last[i], c.known[i] = s, true
			torqueLost = torqueLost || !s.Torque
		}
	}
	return fresh, torqueLost, errs
}

func (c *Controller) allKnown() bool {
	for _, k := range c.known {
		if !k {
			return false
		}
	}
	return true
}

// decide updates the watchdog and the goals, and returns pending clear requests.
func (c *Controller) decide(fresh []bool, torqueLost bool) (clears []chan error, clearAt uint64) {
	now := c.clk.Now()
	c.mu.Lock()
	defer c.mu.Unlock()
	if !c.cfg.DisableWatchdog {
		missing := make([]bool, len(fresh))
		for i := range fresh {
			missing[i] = !fresh[i]
		}
		c.wd.Observe(Observation{Missing: missing, TorqueLost: torqueLost,
			LeaseExpired: c.traj != nil && now > c.leaseEnd})
	}
	if c.wd.Reason() != NoReason {
		c.traj = nil
		if !c.hold && c.allKnown() {
			// Captured once. Following the measured position instead would let the
			// arm creep down under load while halted.
			for i := range c.goals {
				c.goals[i] = c.last[i].Position
			}
			c.hold = true
		}
		clears = c.clears
		c.clears = nil
		return clears, c.clearAt
	}
	if c.traj != nil {
		sp := make([]float64, len(c.goals))
		done := c.traj.At(now-c.started, sp)
		for i, r := range sp {
			c.goals[i] = toTicks(r)
		}
		if done {
			c.traj = nil
		}
	}
	return nil, 0
}

func (c *Controller) write() (errs uint64) {
	if c.cfg.IO == Sync {
		if c.m.SyncWriteGoals(c.cfg.IDs, c.goals) != nil {
			errs++
		}
		return errs
	}
	for i, id := range c.cfg.IDs {
		if c.m.WriteGoal(id, c.goals[i]) != nil {
			errs++
		}
	}
	return errs
}

// enable turns torque on at the present position. The order matters: a rebooted
// servo has goal 0, so torque before goal would drive it to the end stop.
func (c *Controller) enable(fresh []bool) error {
	for i, ok := range fresh {
		if !ok {
			return fmt.Errorf("%w: joint %d does not answer", ErrNotReady, c.cfg.IDs[i])
		}
		c.goals[i] = c.last[i].Position
	}
	if err := c.m.SyncWriteGoals(c.cfg.IDs, c.goals); err != nil {
		return err
	}
	got, err := c.m.SyncReadState(c.cfg.IDs)
	if err != nil {
		return fmt.Errorf("%w: %w", ErrNotReady, err)
	}
	for i, id := range c.cfg.IDs {
		if got[id].Goal != c.goals[i] {
			return fmt.Errorf("%w: joint %d did not take its goal", ErrNotReady, id)
		}
	}
	if err := c.m.SyncWriteTorque(c.cfg.IDs, true); err != nil {
		return err
	}
	if got, err = c.m.SyncReadState(c.cfg.IDs); err != nil {
		return fmt.Errorf("%w: %w", ErrNotReady, err)
	}
	for i, id := range c.cfg.IDs {
		if !got[id].Torque || got[id].Goal != c.goals[i] {
			return fmt.Errorf("%w: joint %d did not enable", ErrNotReady, id)
		}
		c.last[i] = got[id]
	}
	return nil
}

func (c *Controller) mode() Mode {
	switch {
	case c.wd.Reason() != NoReason:
		return Halted
	case c.traj != nil:
		return Moving
	}
	return Idle
}

func (c *Controller) publish(fresh []bool, errs uint64, late bool, io time.Duration,
	clears []chan error, clearErr error, clearAt uint64) {
	c.mu.Lock()
	defer c.mu.Unlock()
	if len(clears) > 0 && clearErr == nil {
		c.wd.Reset()
		c.hold = false
		if c.halts != clearAt {
			// Someone called Halt after the clear was requested. The halt wins.
			c.wd.Trip(Operator)
			clearErr = fmt.Errorf("%w: halted again", ErrNotReady)
		}
	}
	s := &c.snap
	s.Cycle++
	s.Mode, s.Reason, s.LastIO = c.mode(), c.wd.Reason(), io
	s.BusErrs += errs
	if late {
		s.Overruns++
	}
	joints := make([]JointState, len(c.cfg.IDs))
	for i, id := range c.cfg.IDs {
		joints[i] = JointState{ID: id, Position: toRad(c.last[i].Position),
			Goal: toRad(c.goals[i]), TorqueOn: c.last[i].Torque, Fresh: fresh[i]}
	}
	s.Joints = joints // never modified after this, so snapshots can share it
	// Answered last: a caller that moves right after a clear must see the new
	// goals, not the ones from before the arm sagged.
	for _, ch := range clears {
		ch <- clearErr
	}
}

// Snapshot returns the state of the last finished cycle.
func (c *Controller) Snapshot() Snapshot {
	c.mu.Lock()
	defer c.mu.Unlock()
	return c.snap
}

// MoveTo plans a move and starts it on the next cycle. The move halts if
// Heartbeat is not called at least once per lease.
func (c *Controller) MoveTo(target []float64, lease time.Duration) (time.Duration, error) {
	if lease <= 0 {
		return 0, errors.New("arm: lease must be positive")
	}
	c.mu.Lock()
	defer c.mu.Unlock()
	switch {
	case c.mode() == Halted || c.snap.Mode == Halted:
		return 0, fmt.Errorf("%w (%s)", ErrHalted, c.snap.Reason)
	case c.traj != nil:
		return 0, ErrBusy
	}
	from := make([]float64, len(c.snap.Joints))
	for i, j := range c.snap.Joints {
		// From the last goal, not the measured position, so the command stays
		// continuous when the servo trails a little.
		from[i] = j.Goal
	}
	t, err := Plan(from, target, c.cfg.Limits)
	if err != nil {
		return 0, err
	}
	now := c.clk.Now()
	c.traj, c.started, c.lease, c.leaseEnd = t, now, lease, now+lease
	return t.Duration(), nil
}

// Heartbeat renews the lease of the current move.
func (c *Controller) Heartbeat() {
	c.mu.Lock()
	defer c.mu.Unlock()
	c.leaseEnd = c.clk.Now() + c.lease
}

// Halt latches on the next cycle.
func (c *Controller) Halt() {
	c.mu.Lock()
	defer c.mu.Unlock()
	c.halts++
	c.wd.Trip(Operator)
}

// ClearFault asks the loop to re-enable the arm. The result arrives on the
// returned channel after the next cycle.
func (c *Controller) ClearFault() <-chan error {
	ch := make(chan error, 1)
	c.mu.Lock()
	defer c.mu.Unlock()
	if c.wd.Reason() == NoReason {
		ch <- nil
		return ch
	}
	c.clears = append(c.clears, ch)
	c.clearAt = c.halts
	return ch
}
