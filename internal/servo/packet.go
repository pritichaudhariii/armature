// Package servo speaks a Feetech-style half-duplex servo protocol:
//
//	FF FF id len instr|status params... checksum
//
// len counts everything after itself; the checksum is the inverted low byte of
// the sum from id to the last param.
package servo

import (
	"errors"
	"fmt"
)

const (
	InstRead      = 0x02
	InstWrite     = 0x03
	InstSyncRead  = 0x82
	InstSyncWrite = 0x83

	BroadcastID = 0xFE

	header    = 0xFF
	minLen    = 2 // instr + checksum
	maxLen    = 250
	MaxParams = maxLen - minLen
)

var (
	ErrShort    = errors.New("servo: incomplete packet")
	ErrChecksum = errors.New("servo: bad checksum")
	ErrFraming  = errors.New("servo: bad framing")
	ErrTimeout  = errors.New("servo: timeout")
)

// Packet is an instruction (Code is the opcode) or a status reply (Code is the
// servo's error byte).
type Packet struct {
	ID     byte
	Code   byte
	Params []byte
}

// Encode appends p to dst.
func (p Packet) Encode(dst []byte) ([]byte, error) {
	if len(p.Params) > MaxParams {
		return dst, fmt.Errorf("servo: %d params, max %d", len(p.Params), MaxParams)
	}
	if p.ID == header {
		return dst, fmt.Errorf("%w: id 0xff is reserved", ErrFraming)
	}
	n := byte(len(p.Params) + minLen)
	sum := p.ID + n + p.Code
	dst = append(dst, header, header, p.ID, n, p.Code)
	for _, b := range p.Params {
		sum += b
		dst = append(dst, b)
	}
	return append(dst, ^sum), nil
}

// Decode reads one packet from the front of buf and returns the bytes to
// discard. On ErrShort it wants more input; n then covers only leading noise.
// On ErrChecksum or ErrFraming n is at least 1, so a caller that drops n bytes
// and retries always finishes and finds the next good packet.
func Decode(buf []byte) (p Packet, n int, err error) {
	for n < len(buf) && buf[n] != header {
		n++
	}
	b := buf[n:]
	if len(b) < 4 {
		return Packet{}, n, ErrShort
	}
	if b[1] != header || b[2] == header {
		return Packet{}, n + 1, ErrFraming
	}
	l := int(b[3])
	if l < minLen || l > maxLen {
		return Packet{}, n + 1, ErrFraming
	}
	total := 4 + l
	if len(b) < total {
		return Packet{}, n, ErrShort
	}
	var sum byte
	for _, c := range b[2 : total-1] {
		sum += c
	}
	if ^sum != b[total-1] {
		// Drop one byte, not the whole frame: the length itself may be the
		// corrupt byte, and a good packet may start inside the claimed frame.
		return Packet{}, n + 1, ErrChecksum
	}
	return Packet{ID: b[2], Code: b[4], Params: append([]byte(nil), b[5:total-1]...)}, n + total, nil
}
