package arm_test

import (
	"errors"
	"math"
	"testing"
	"time"

	"github.com/pritichaudhariii/armature/internal/arm"
	"github.com/pritichaudhariii/armature/internal/clock"
	"github.com/pritichaudhariii/armature/internal/servo"
	"github.com/pritichaudhariii/armature/internal/simbus"
)

type rig struct {
	t   *testing.T
	clk *clock.Virtual
	bus *simbus.Bus
	c   *arm.Controller
}

func newRig(t *testing.T, edit func(*arm.Config)) *rig {
	t.Helper()
	cfg := arm.DefaultConfig()
	if edit != nil {
		edit(&cfg)
	}
	clk := &clock.Virtual{}
	bus := simbus.New(clk, simbus.DefaultTiming(), 1, cfg.IDs, 2048)
	c, err := arm.New(cfg, servo.NewMaster(bus, 12*time.Millisecond, clk.Now), clk)
	if err != nil {
		t.Fatal(err)
	}
	return &rig{t, clk, bus, c}
}

func (r *rig) steps(n int) {
	for range n {
		r.c.Step()
		r.c.Heartbeat()
	}
}

func (r *rig) clear() error {
	ch := r.c.ClearFault()
	r.c.Step()
	return <-ch
}

func (r *rig) mustClear() {
	r.t.Helper()
	if err := r.clear(); err != nil {
		r.t.Fatal(err)
	}
}

func (r *rig) move() {
	r.t.Helper()
	if _, err := r.c.MoveTo([]float64{1, 1, 1, 1, 1, 1}, 200*time.Millisecond); err != nil {
		r.t.Fatal(err)
	}
}

func (r *rig) wantHalt(reason arm.Reason) {
	r.t.Helper()
	if s := r.c.Snapshot(); s.Mode != arm.Halted || s.Reason != reason {
		r.t.Fatalf("mode %v reason %q, want halted %q", s.Mode, s.Reason, reason)
	}
}

func TestStartsHaltedAndMovesAfterClear(t *testing.T) {
	r := newRig(t, nil)
	r.steps(2)
	r.wantHalt(arm.Startup)
	if _, err := r.c.MoveTo(make([]float64, 6), time.Second); !errors.Is(err, arm.ErrHalted) {
		t.Fatalf("move while halted: %v", err)
	}
	r.mustClear()
	r.move()
	if _, err := r.c.MoveTo(make([]float64, 6), time.Second); !errors.Is(err, arm.ErrBusy) {
		t.Fatalf("second move: %v", err)
	}
	r.steps(300)
	s := r.c.Snapshot()
	if s.Mode != arm.Idle {
		t.Fatalf("mode %v", s.Mode)
	}
	for _, j := range s.Joints {
		if math.Abs(j.Position-1) > 0.01 {
			t.Errorf("joint %d at %.3f, want 1", j.ID, j.Position)
		}
	}
}

func TestSyncHoldsRateAndPerJointDoesNot(t *testing.T) {
	for _, tc := range []struct {
		io   arm.IOMode
		hold bool
	}{{arm.Sync, true}, {arm.PerJoint, false}} {
		r := newRig(t, func(c *arm.Config) { c.IO = tc.io })
		r.mustClear()
		before := r.c.Snapshot().Overruns
		r.steps(200)
		over := r.c.Snapshot().Overruns - before
		write, _ := r.bus.Skew()
		if tc.hold && (over != 0 || write != 0) {
			t.Errorf("sync: %d overruns, write skew %v", over, write)
		}
		if !tc.hold && (over != 200 || write == 0) {
			t.Errorf("per-joint: %d overruns of 200, write skew %v", over, write)
		}
	}
}

// The servo answers every read after the reboot, so only lost torque shows it.
func TestSilentRebootLatchesAndClearDoesNotJump(t *testing.T) {
	r := newRig(t, nil)
	r.mustClear()
	r.move()
	r.steps(60)
	r.bus.BrownOut(3, 0)
	r.steps(1)
	r.wantHalt(arm.ServoReset)
	held := r.bus.Position(1)
	r.steps(50)
	r.wantHalt(arm.ServoReset) // still latched
	if d := math.Abs(r.bus.Position(1) - held); d > 25 {
		t.Errorf("healthy joint moved %.0f ticks after the halt", d)
	}
	sagged := r.bus.Position(3)
	r.mustClear()
	r.steps(5)
	if d := math.Abs(r.bus.Position(3) - sagged); d > 10 {
		t.Errorf("joint 3 jumped %.0f ticks on clear", d)
	}
	if s := r.c.Snapshot(); s.Mode != arm.Idle || !s.Joints[2].TorqueOn {
		t.Errorf("after clear: %+v", s)
	}
}

func TestWithoutWatchdogRebootGoesUnnoticed(t *testing.T) {
	r := newRig(t, func(c *arm.Config) { c.DisableWatchdog = true })
	r.mustClear()
	r.move()
	r.steps(60)
	r.bus.BrownOut(3, 0)
	r.steps(300)
	s := r.c.Snapshot()
	if s.Mode != arm.Idle || math.Abs(s.Joints[2].Position-1) < 0.5 {
		t.Fatalf("expected a move reported done with joint 3 far off: %+v", s)
	}
}

func TestBusTimeoutNeedsConsecutiveMisses(t *testing.T) {
	r := newRig(t, nil)
	r.mustClear()
	r.move()
	r.steps(10)
	r.bus.CorruptReplies(1)
	r.steps(10)
	if s := r.c.Snapshot(); s.Mode != arm.Moving || s.BusErrs != 1 {
		t.Fatalf("one bad checksum: mode %v, %d bus errors", s.Mode, s.BusErrs)
	}
	r.bus.Silence(5, time.Second)
	r.steps(2)
	if m := r.c.Snapshot().Mode; m != arm.Moving {
		t.Fatalf("halted after two misses: %v", m)
	}
	r.steps(1)
	r.wantHalt(arm.BusTimeout)
	if err := r.clear(); !errors.Is(err, arm.ErrNotReady) {
		t.Fatalf("clear with a silent joint: %v", err)
	}
	r.wantHalt(arm.BusTimeout)
	r.steps(150)
	r.mustClear()
}

func TestStalledClientHalts(t *testing.T) {
	r := newRig(t, nil)
	r.mustClear()
	r.move()
	start := r.clk.Now()
	for r.c.Snapshot().Mode != arm.Halted {
		r.c.Step()
		if r.clk.Now()-start > time.Second {
			t.Fatal("never halted")
		}
	}
	r.wantHalt(arm.ClientStalled)
	if el := r.clk.Now() - start; el < 200*time.Millisecond || el > 220*time.Millisecond {
		t.Errorf("halted after %v, lease is 200ms", el)
	}
}

// haltOnSleep calls Halt in the middle of the bus traffic of a clear.
type haltOnSleep struct {
	clock.Virtual
	halt func()
	from time.Duration
}

func (h *haltOnSleep) SleepUntil(t time.Duration) {
	h.Virtual.SleepUntil(t)
	if h.halt != nil && t > h.from {
		h.halt()
		h.halt = nil
	}
}

func TestHaltDuringClearWins(t *testing.T) {
	// The clear starts at 10 ms: 12 ms is inside the state read, 20 ms is while
	// torque is being enabled.
	for _, from := range []time.Duration{12 * time.Millisecond, 20 * time.Millisecond} {
		cfg := arm.DefaultConfig()
		clk := &haltOnSleep{from: from}
		bus := simbus.New(clk, simbus.DefaultTiming(), 1, cfg.IDs, 2048)
		c, err := arm.New(cfg, servo.NewMaster(bus, 12*time.Millisecond, clk.Now), clk)
		if err != nil {
			t.Fatal(err)
		}
		c.Step()
		ch := c.ClearFault()
		clk.halt = c.Halt
		c.Step()
		if clk.halt != nil {
			t.Fatal("halt was never injected")
		}
		if err := <-ch; err == nil {
			t.Fatalf("halt at %v: clear succeeded", from)
		}
		if s := c.Snapshot(); s.Mode != arm.Halted {
			t.Fatalf("halt at %v: mode %v", from, s.Mode)
		}
	}
}

func TestTrajectoryStaysInsideLimits(t *testing.T) {
	l := arm.DefaultLimits()
	const dt = time.Millisecond
	for _, d := range []float64{0, 0.001, 0.05, 0.3, 1, 2.6} {
		tr, err := arm.Plan([]float64{0, 0}, []float64{d, -d / 2}, l)
		if err != nil {
			t.Fatal(err)
		}
		a, b, c := make([]float64, 2), make([]float64, 2), make([]float64, 2)
		for el := dt; el < tr.Duration()-dt; el += dt {
			tr.At(el-dt, a)
			tr.At(el, b)
			tr.At(el+dt, c)
			h := dt.Seconds()
			if v := math.Abs(c[0]-a[0]) / (2 * h); v > l.MaxSpeed*1.001 {
				t.Fatalf("d=%v speed %v", d, v)
			}
			if v := math.Abs(c[0]-2*b[0]+a[0]) / (h * h); v > l.MaxAccel*1.001 {
				t.Fatalf("d=%v accel %v", d, v)
			}
		}
		if !tr.At(tr.Duration(), b) || b[0] != d || b[1] != -d/2 {
			t.Fatalf("d=%v ends at %v", d, b)
		}
	}
	for _, bad := range []float64{2.7, math.NaN(), math.Inf(-1)} {
		if _, err := arm.Plan([]float64{0}, []float64{bad}, l); !errors.Is(err, arm.ErrLimits) {
			t.Errorf("target %v accepted", bad)
		}
	}
}
