package simbus

import (
	"testing"
	"time"

	"github.com/pritichaudhariii/armature/internal/clock"
	"github.com/pritichaudhariii/armature/internal/servo"
)

// Checks the timing model against a hand calculation.
func TestWireTime(t *testing.T) {
	tm := Timing{Baud: 1_000_000, ReturnDelay: 500 * time.Microsecond, HostLatency: time.Millisecond}
	ids := []byte{1, 2, 3, 4, 5, 6}
	clk := &clock.Virtual{}
	m := servo.NewMaster(New(clk, tm, 1, ids, 2048), 12*time.Millisecond, clk.Now)
	if _, err := m.ReadState(1); err != nil {
		t.Fatal(err)
	}
	// 8 bytes out, 30 back at 10 us each, one return delay, one adapter delay.
	if want := 1880 * time.Microsecond; clk.Now() != want {
		t.Errorf("one read took %v, want %v", clk.Now(), want)
	}
	start := clk.Now()
	if _, err := m.SyncReadState(ids); err != nil {
		t.Fatal(err)
	}
	// 14 bytes out, 6 x (500 us + 30 bytes) back, one adapter delay.
	if got, want := clk.Now()-start, 5940*time.Microsecond; got != want {
		t.Errorf("sync read took %v, want %v", got, want)
	}
}

func TestSyncReadReturnsThePartThatAnswered(t *testing.T) {
	clk := &clock.Virtual{}
	ids := []byte{1, 2, 3}
	b := New(clk, DefaultTiming(), 1, ids, 2048)
	m := servo.NewMaster(b, 12*time.Millisecond, clk.Now)
	b.Silence(2, time.Second)
	got, err := m.SyncReadState(ids)
	if err == nil || len(got) != 2 {
		t.Fatalf("got %d joints, err %v", len(got), err)
	}
	if clk.Now() > 13*time.Millisecond {
		t.Errorf("silent servo held the bus for %v", clk.Now())
	}
}
