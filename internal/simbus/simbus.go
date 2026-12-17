// Package simbus simulates servos on a half-duplex serial bus. It charges wire
// time for every byte, so loop rates measured on it follow from Timing and not
// from any device.
package simbus

import (
	"encoding/binary"
	"math"
	"math/rand/v2"
	"sync"
	"time"

	"github.com/pritichaudhariii/armature/internal/clock"
	"github.com/pritichaudhariii/armature/internal/servo"
)

// Timing is the whole timing model.
type Timing struct {
	Baud        int
	ReturnDelay time.Duration // servo's wait before each status reply
	HostLatency time.Duration // USB-serial adapter delay, once per reply burst
	HostJitter  time.Duration // extra uniform [0, HostJitter) per burst
}

// DefaultTiming: 1 Mbaud 8N1, the 500 us return delay that Dynamixel documents
// as its factory default, and the 1 ms minimum of an FTDI latency timer.
func DefaultTiming() Timing {
	return Timing{Baud: 1_000_000, ReturnDelay: 500 * time.Microsecond,
		HostLatency: time.Millisecond, HostJitter: 200 * time.Microsecond}
}

func (t Timing) wire(bytes int) time.Duration {
	return time.Duration(bytes) * 10 * time.Second / time.Duration(t.Baud)
}

const (
	maxSpeed = 8000.0 // ticks/s towards the goal with torque on
	sagSpeed = 400.0  // ticks/s downwards with torque off
)

type joint struct {
	reg        [servo.RegCount]byte
	pos        float64
	at         time.Duration // time pos is valid for
	silentTill time.Duration
	goalAt     time.Duration // when the last goal write took effect
	sampledAt  time.Duration
}

func (j *joint) goal() float64 {
	return float64(binary.LittleEndian.Uint16(j.reg[servo.RegGoal:]))
}

func (j *joint) advance(t time.Duration) {
	dt := (t - j.at).Seconds()
	if dt <= 0 {
		return
	}
	j.at = t
	if j.reg[servo.RegTorque] == 1 {
		d := j.goal() - j.pos
		j.pos += math.Copysign(min(math.Abs(d), maxSpeed*dt), d)
	} else {
		j.pos = max(0, j.pos-sagSpeed*dt)
	}
	binary.LittleEndian.PutUint16(j.reg[servo.RegPosition:], uint16(math.Round(j.pos)))
}

type segment struct {
	at time.Duration
	b  []byte
}

// Bus implements servo.Port. Fault injection is safe from other goroutines.
type Bus struct {
	clk    clock.Clock
	timing Timing

	mu      sync.Mutex
	rng     *rand.Rand
	joints  map[byte]*joint
	pending []segment
	corrupt int
}

// New puts one servo per id on the bus, torque off, at position start.
func New(clk clock.Clock, t Timing, seed uint64, ids []byte, start uint16) *Bus {
	b := &Bus{clk: clk, timing: t, rng: rand.New(rand.NewPCG(seed, 1)), joints: map[byte]*joint{}}
	for _, id := range ids {
		j := &joint{pos: float64(start), at: clk.Now()}
		binary.LittleEndian.PutUint16(j.reg[servo.RegPosition:], start)
		j.reg[servo.RegVoltage], j.reg[servo.RegTemp] = 120, 30
		b.joints[id] = j
	}
	return b
}

func (b *Bus) Flush() {
	b.mu.Lock()
	defer b.mu.Unlock()
	b.pending = nil
}

// Write puts bytes on the wire and returns when the last bit has left.
func (b *Bus) Write(p []byte) error {
	b.clk.SleepUntil(b.clk.Now() + b.timing.wire(len(p)))
	b.mu.Lock()
	defer b.mu.Unlock()
	// Servos ignore what they cannot parse; the master sees a timeout.
	if pkt, _, err := servo.Decode(p); err == nil {
		b.execute(pkt, b.clk.Now())
	}
	return nil
}

func (b *Bus) execute(p servo.Packet, now time.Duration) {
	replyAt := now
	var burst []segment
	reply := func(id byte, read bool, addr, n int) {
		replyAt += b.timing.ReturnDelay
		j := b.live(id, now)
		var params []byte
		if j != nil && read && addr+n <= servo.RegCount {
			// Each servo samples when its own turn comes, the conservative case
			// for sync-read skew.
			j.advance(replyAt)
			j.sampledAt = replyAt
			params = j.reg[addr : addr+n]
		}
		// A silent servo's slot still passes; the others keep their turns.
		replyAt += b.timing.wire(6 + n)
		if j == nil {
			return
		}
		raw, err := servo.Packet{ID: id, Params: params}.Encode(nil)
		if err != nil {
			return
		}
		if b.corrupt > 0 {
			b.corrupt--
			raw[len(raw)-1] ^= 0x01
		}
		burst = append(burst, segment{b: raw})
	}
	a := p.Params
	switch {
	case p.Code == servo.InstRead && len(a) == 2:
		reply(p.ID, true, int(a[0]), int(a[1]))
	case p.Code == servo.InstSyncRead && len(a) > 2:
		for _, id := range a[2:] {
			reply(id, true, int(a[0]), int(a[1]))
		}
	case p.Code == servo.InstWrite && len(a) > 1:
		b.store(p.ID, int(a[0]), a[1:], now)
		reply(p.ID, false, 0, 0)
	case p.Code == servo.InstSyncWrite && len(a) > 2:
		n := int(a[1])
		for rest := a[2:]; len(rest) >= n+1; rest = rest[n+1:] {
			b.store(rest[0], int(a[0]), rest[1:n+1], now)
		}
	}
	arrive := replyAt + b.timing.HostLatency
	if b.timing.HostJitter > 0 {
		arrive += time.Duration(b.rng.Int64N(int64(b.timing.HostJitter)))
	}
	for _, s := range burst {
		s.at = arrive
		b.pending = append(b.pending, s)
	}
}

func (b *Bus) live(id byte, now time.Duration) *joint {
	if j := b.joints[id]; j != nil && now >= j.silentTill {
		return j
	}
	return nil
}

func (b *Bus) store(id byte, addr int, v []byte, now time.Duration) {
	j := b.live(id, now)
	if j == nil || addr+len(v) > servo.RegCount {
		return
	}
	j.advance(now)
	copy(j.reg[addr:], v)
	if addr == servo.RegGoal {
		j.goalAt = now
	}
}

// Read waits for the next reply on the wire.
func (b *Bus) Read(p []byte, timeout time.Duration) (int, error) {
	deadline := b.clk.Now() + timeout
	b.mu.Lock()
	if len(b.pending) == 0 || b.pending[0].at > deadline {
		b.mu.Unlock()
		b.clk.SleepUntil(deadline)
		return 0, servo.ErrTimeout
	}
	s := &b.pending[0]
	at := s.at
	n := copy(p, s.b)
	if s.b = s.b[n:]; len(s.b) == 0 {
		b.pending = b.pending[1:]
	}
	b.mu.Unlock()
	b.clk.SleepUntil(at)
	return n, nil
}

// BrownOut reboots a servo: RAM registers go back to zero (torque off, goal 0)
// and it does not answer for silent.
func (b *Bus) BrownOut(id byte, silent time.Duration) {
	b.mu.Lock()
	defer b.mu.Unlock()
	j, now := b.joints[id], b.clk.Now()
	j.advance(now)
	j.reg[servo.RegTorque] = 0
	binary.LittleEndian.PutUint16(j.reg[servo.RegGoal:], 0)
	j.silentTill = now + silent
}

// Silence stops a servo answering or obeying for d, without a reboot.
func (b *Bus) Silence(id byte, d time.Duration) {
	b.mu.Lock()
	defer b.mu.Unlock()
	b.joints[id].silentTill = b.clk.Now() + d
}

// CorruptReplies breaks the checksum of the next n replies.
func (b *Bus) CorruptReplies(n int) {
	b.mu.Lock()
	defer b.mu.Unlock()
	b.corrupt = n
}

// Position is the true joint position, which the controller cannot see.
func (b *Bus) Position(id byte) float64 {
	b.mu.Lock()
	defer b.mu.Unlock()
	j := b.joints[id]
	j.advance(b.clk.Now())
	return j.pos
}

// Skew returns the spread across joints of the last goal-write times and of the
// last position-sample times.
func (b *Bus) Skew() (write, sample time.Duration) {
	b.mu.Lock()
	defer b.mu.Unlock()
	spread := func(f func(*joint) time.Duration) time.Duration {
		lo, hi := time.Duration(math.MaxInt64), time.Duration(0)
		for _, j := range b.joints {
			lo, hi = min(lo, f(j)), max(hi, f(j))
		}
		return hi - lo
	}
	return spread(func(j *joint) time.Duration { return j.goalAt }),
		spread(func(j *joint) time.Duration { return j.sampledAt })
}
