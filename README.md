# armature

A control loop in Go for a 6-joint servo arm, with a serial servo protocol, a
watchdog and a gRPC API. **Everything here runs on a simulated servo bus. It has
never driven a real arm, a real servo or a Raspberry Pi.** The loop rates below
follow from the timing model of that bus, not from a device.

![Control loop rate: 44.7 Hz with one exchange per joint, 100.0 Hz with sync read and write](docs/results.svg)

## The two problems

**1. Per-joint I/O is too slow for the loop.** Servos share one half-duplex wire.
Asking each joint in turn costs 12 exchanges per cycle (6 reads, 6 writes), and
each one pays the servo's return delay and the USB-serial adapter's latency. The
fix is one sync-read and one sync-write per cycle.

| io | achieved Hz (target 100) | bus time p50 | late cycles | write skew between joints |
|---|---|---|---|---|
| `per-joint` | 44.7 | 22.38 ms | 10000 of 10000 | 9.18 ms |
| `sync` | 100.0 | 6.30 ms | 0 of 10000 | 0.00 ms |

The gap depends on the adapter. With 0 ms adapter latency, per-joint reaches
96.3 Hz. With 2 ms it falls to 29.1 Hz. With 16 ms, a common FTDI default, even
sync reaches only 46.9 Hz. The full sweep is in
[results/bench.md](results/bench.md).

**2. A servo that reboots looks healthy.** After a brown-out the servo answers
every read, but its torque is off and its goal register is zero. A loop that only
checks for replies finishes the move and reports success. The fix reads torque in
the same block as position and latches a halt when it is lost.

| fault halfway through a move | watchdog off | watchdog on |
|---|---|---|
| joint reboots, answers at once | "idle", joint 1.469 rad off target | halted, 10.0 ms |
| joint stops answering | "idle", joint 0.395 rad off target | halted, 37.2 ms |
| every reply corrupt | "idle", on target, but blind | halted, 37.2 ms |
| client stops renewing a 200 ms lease | move carries on | halted, 210.0 ms |
| one corrupt reply | move completes | move completes |

Times run from the fault to the end of the cycle that halted. Faults are injected
just before a read, so this is the best case; one just after a read adds up to a
cycle. The watchdog stops the arm. It does not save the rebooted joint, which
sags in both columns.

Both tables come from `make bench` on an Apple silicon Mac (8 cores, 8 GB).
The benchmark uses virtual time and a fixed seed, so the machine does not matter,
and CI checks that Linux produces the same file.

## Timing model

| parameter | value | basis |
|---|---|---|
| wire | 1 Mbaud, 10 bits per byte | common setting for these servos |
| return delay | 500 us before each status reply | Dynamixel's documented factory default |
| adapter latency | 1 ms per reply burst, plus 0 to 0.2 ms jitter | minimum FTDI latency timer; jitter is an assumption |
| state block | 24 bytes per joint | Feetech STS register layout, 40 to 63 |
| sampling | each servo samples when its own reply starts | conservative assumption |

Because of the last row, sync-read positions are still 4.00 ms apart across
joints (10.31 ms for per-joint). Only the writes land together.

## How it works

```
gRPC client -> server -> controller (one goroutine) -> master -> port -> simulated bus
```

- `internal/servo`: packet codec and bus master. Discards stale bytes before each
  exchange and returns the joints that did answer.
- `internal/simbus`: servos, wire time and fault injection.
- `internal/arm`: control loop, minimum-jerk trajectory with speed, acceleration
  and angle limits, and the watchdog.
- `internal/server`: `StreamState`, `MoveTo`, `Heartbeat`, `Halt`, `ClearFault`,
  and Prometheus metrics at `/metrics`.

The arm starts halted. `ClearFault` writes each joint's present position as its
goal, reads it back, and only then turns torque on. The other order would drive a
rebooted servo, whose goal is zero, towards its end stop.

## Run it

Needs Go 1.26 or newer.

```
make build
./bin/armature -brownout 20s &        # simulated arm, joint 3 reboots after 20 s
./bin/armctl clear
./bin/armctl move 1 0.5 -0.5 0 0.3 1  # radians
./bin/armctl state
./bin/armature -io per-joint          # the slow loop
make bench                            # rewrites results/bench.md
```

The server runs on wall time, where the operating system adds its own jitter.
Those rates are not measured here.

## Tests

`make test` runs with the race detector. The tests cover both loops, each fault,
the latch, a `Halt` that arrives during a `ClearFault`, trajectory limits, the
timing model against hand-calculated values, and the API over gRPC with a client
that never reads its stream. `make fuzz` fuzzes the packet decoder. CI runs both,
plus `make check`, which fails if the conclusions above stop holding.

## Design choices

- **One goroutine owns the bus.** No locks around I/O, and the API never waits for
  the wire except in `ClearFault`. The cost is that commands wait for the next cycle.
- **Three missed replies in a row before a halt.** One bad checksum does not stop
  the arm, but a dead joint takes about 37 ms to notice.
- **Torque loss halts at once.** It arrives in a packet with a valid checksum, so
  it is not line noise.
- **Halting holds position.** Cutting torque would drop the arm.
- **A move needs a lease.** This catches a client that hangs with its connection
  open, at the price of a heartbeat call.
- **A move cannot be replaced while it runs.** Blending from a moving start needs a
  different trajectory; today the caller gets an error.
- **Sync writes are not acknowledged.** The loop repeats goals every cycle, also
  while halted, so a lost one is corrected 10 ms later.

## What this does not do

- No hardware: no arm, no Raspberry Pi, no nightly hardware run. There is no
  serial-port driver either; a real one would implement `servo.Port`.
- The protocol follows the Feetech/Dynamixel 1.0 packet format but was never
  checked against a real servo.
- The brown-out is an injected fault, not one seen on a device.
- The watchdog runs inside the controller process. If that process dies, the
  servos hold their last goal and nothing halts them.
- No collision checks, inverse kinematics, gravity model or current limits.
- No authentication or TLS. The server listens on loopback by default.

MIT license.
