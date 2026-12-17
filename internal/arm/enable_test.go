package arm_test

import (
	"slices"
	"testing"
	"time"

	"github.com/pritichaudhariii/armature/internal/arm"
	"github.com/pritichaudhariii/armature/internal/clock"
	"github.com/pritichaudhariii/armature/internal/servo"
	"github.com/pritichaudhariii/armature/internal/simbus"
)

// recorder notes the register address of every sync write.
type recorder struct {
	*simbus.Bus
	wrote []byte
}

func (r *recorder) Write(b []byte) error {
	if p, _, err := servo.Decode(b); err == nil && p.Code == servo.InstSyncWrite {
		r.wrote = append(r.wrote, p.Params[0])
	}
	return r.Bus.Write(b)
}

// A rebooted servo has goal 0. The simulated joint is too slow to show a large
// jump in the 0.5 ms between two writes, so the order is checked on the wire.
func TestClearWritesGoalsBeforeTorque(t *testing.T) {
	cfg := arm.DefaultConfig()
	clk := &clock.Virtual{}
	port := &recorder{Bus: simbus.New(clk, simbus.DefaultTiming(), 1, cfg.IDs, 2048)}
	c, err := arm.New(cfg, servo.NewMaster(port, 12*time.Millisecond, clk.Now), clk)
	if err != nil {
		t.Fatal(err)
	}
	ch := c.ClearFault()
	c.Step()
	if err := <-ch; err != nil {
		t.Fatal(err)
	}
	if want := []byte{servo.RegGoal, servo.RegTorque}; !slices.Equal(port.wrote, want) {
		t.Fatalf("sync writes went to registers %v, want %v", port.wrote, want)
	}
}
