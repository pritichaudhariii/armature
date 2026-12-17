package servo

import (
	"encoding/binary"
	"errors"
	"fmt"
	"time"
)

// Port is a half-duplex byte link. Read returns ErrTimeout when nothing arrives
// before the timeout. Flush drops received bytes that were not read yet.
type Port interface {
	Write(b []byte) error
	Read(b []byte, timeout time.Duration) (int, error)
	Flush()
}

// Master runs request/reply exchanges. It is not safe for concurrent use: the
// bus has one owner, the control loop.
type Master struct {
	port    Port
	timeout time.Duration
	now     func() time.Duration
	tx      []byte
	rx      []byte
}

// NewMaster uses timeout as the budget for one whole exchange.
func NewMaster(p Port, timeout time.Duration, now func() time.Duration) *Master {
	return &Master{port: p, timeout: timeout, now: now}
}

func (m *Master) send(p Packet) error {
	// Bytes left over from an exchange that timed out must not be read as the
	// answer to this one.
	m.port.Flush()
	var err error
	if m.tx, err = p.Encode(m.tx[:0]); err != nil {
		return err
	}
	return m.port.Write(m.tx)
}

// collect gathers status packets for ids until all answered or time is up. It
// returns whatever arrived; err describes why something is missing.
func (m *Master) collect(ids []byte, paramLen int) (map[byte]Packet, error) {
	want := make(map[byte]bool, len(ids))
	for _, id := range ids {
		want[id] = true
	}
	got := make(map[byte]Packet, len(ids))
	deadline := m.now() + m.timeout
	var (
		chunk [256]byte
		bad   error
	)
	m.rx = m.rx[:0]
	for len(got) < len(ids) {
		left := deadline - m.now()
		if left <= 0 {
			return got, errors.Join(ErrTimeout, bad)
		}
		n, err := m.port.Read(chunk[:], left)
		if err != nil {
			return got, errors.Join(err, bad)
		}
		m.rx = append(m.rx, chunk[:n]...)
		for {
			p, used, err := Decode(m.rx)
			m.rx = m.rx[used:]
			if errors.Is(err, ErrShort) {
				break
			}
			if err != nil {
				if bad == nil || errors.Is(err, ErrChecksum) {
					bad = err
				}
				continue
			}
			if want[p.ID] && len(p.Params) == paramLen {
				got[p.ID] = p
			}
		}
	}
	return got, nil
}

// ReadState reads one joint's state block.
func (m *Master) ReadState(id byte) (State, error) {
	if err := m.send(Packet{ID: id, Code: InstRead, Params: []byte{StateAddr, StateLen}}); err != nil {
		return State{}, err
	}
	got, err := m.collect([]byte{id}, StateLen)
	if err != nil {
		return State{}, fmt.Errorf("read joint %d: %w", id, err)
	}
	return decodeState(got[id].Params), nil
}

// SyncReadState reads every joint with one request. Joints that did not answer
// are absent from the map, and err says why.
func (m *Master) SyncReadState(ids []byte) (map[byte]State, error) {
	params := append([]byte{StateAddr, StateLen}, ids...)
	if err := m.send(Packet{ID: BroadcastID, Code: InstSyncRead, Params: params}); err != nil {
		return nil, err
	}
	got, err := m.collect(ids, StateLen)
	out := make(map[byte]State, len(got))
	for id, p := range got {
		out[id] = decodeState(p.Params)
	}
	if err != nil {
		err = fmt.Errorf("sync read: %w", err)
	}
	return out, err
}

// WriteGoal writes one goal and waits for the servo's acknowledgement.
func (m *Master) WriteGoal(id byte, goal uint16) error {
	p := binary.LittleEndian.AppendUint16([]byte{RegGoal}, goal)
	if err := m.send(Packet{ID: id, Code: InstWrite, Params: p}); err != nil {
		return err
	}
	if _, err := m.collect([]byte{id}, 0); err != nil {
		return fmt.Errorf("write joint %d: %w", id, err)
	}
	return nil
}

// SyncWriteGoals writes every goal in one broadcast. There is no
// acknowledgement; the next state read shows the goal register.
func (m *Master) SyncWriteGoals(ids []byte, goals []uint16) error {
	p := []byte{RegGoal, 2}
	for i, id := range ids {
		p = binary.LittleEndian.AppendUint16(append(p, id), goals[i])
	}
	return m.send(Packet{ID: BroadcastID, Code: InstSyncWrite, Params: p})
}

// SyncWriteTorque switches torque on every joint in one broadcast.
func (m *Master) SyncWriteTorque(ids []byte, on bool) error {
	var v byte
	if on {
		v = 1
	}
	p := []byte{RegTorque, 1}
	for _, id := range ids {
		p = append(p, id, v)
	}
	return m.send(Packet{ID: BroadcastID, Code: InstSyncWrite, Params: p})
}
