// Package clock lets the same controller run on wall time or on virtual time.
package clock

import (
	"sync"
	"time"
)

// Clock reports time since an arbitrary start.
type Clock interface {
	Now() time.Duration
	SleepUntil(t time.Duration)
}

// Virtual moves only when something sleeps on it.
type Virtual struct {
	mu  sync.Mutex
	now time.Duration
}

func (v *Virtual) Now() time.Duration {
	v.mu.Lock()
	defer v.mu.Unlock()
	return v.now
}

// SleepUntil never moves time backwards.
func (v *Virtual) SleepUntil(t time.Duration) {
	v.mu.Lock()
	defer v.mu.Unlock()
	v.now = max(v.now, t)
}

// Real is the monotonic wall clock.
type Real struct{ start time.Time }

func NewReal() *Real { return &Real{start: time.Now()} }

func (r *Real) Now() time.Duration { return time.Since(r.start) }

func (r *Real) SleepUntil(t time.Duration) { time.Sleep(t - r.Now()) }
