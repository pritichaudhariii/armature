package servo

import (
	"bytes"
	"errors"
	"testing"
)

func TestEncodeKnownBytes(t *testing.T) {
	// Read 2 bytes at 0x38 from servo 1; checksum = ^(01+04+02+38+02) = BE.
	got, err := Packet{ID: 1, Code: InstRead, Params: []byte{0x38, 0x02}}.Encode(nil)
	want := []byte{0xFF, 0xFF, 0x01, 0x04, 0x02, 0x38, 0x02, 0xBE}
	if err != nil || !bytes.Equal(got, want) {
		t.Fatalf("% x, %v; want % x", got, err, want)
	}
}

func drain(buf []byte) (out []Packet) {
	for {
		p, n, err := Decode(buf)
		buf = buf[n:]
		if errors.Is(err, ErrShort) {
			return out
		}
		if err == nil {
			out = append(out, p)
		}
	}
}

func TestDecodeFindsPacketAfterDamage(t *testing.T) {
	good, _ := Packet{ID: 2, Params: []byte{7}}.Encode(nil)
	bad := bytes.Clone(good)
	bad[3] = 9 // corrupt length: the claimed frame swallows the next packet
	got := drain(append(append(bad, good...), good...))
	if len(got) != 2 {
		t.Fatalf("recovered %d packets, want 2", len(got))
	}
}

func TestEveryBitFlipIsRejected(t *testing.T) {
	good, _ := Packet{ID: 3, Params: []byte{1, 2, 3, 4}}.Encode(nil)
	for i := range len(good) * 8 {
		b := bytes.Clone(good)
		b[i/8] ^= 1 << (i % 8)
		if p, _, err := Decode(b); err == nil {
			t.Errorf("bit %d flipped, decoded %+v", i, p)
		}
	}
}

func FuzzDecode(f *testing.F) {
	good, _ := Packet{ID: 1, Code: InstRead, Params: []byte{40, 24}}.Encode(nil)
	f.Add(good)
	f.Add([]byte{0xFF, 0xFF, 0xFF, 0x01, 0x02, 0x00, 0xFC})
	f.Fuzz(func(t *testing.T, b []byte) {
		p, n, err := Decode(b)
		if n < 0 || n > len(b) {
			t.Fatalf("consumed %d of %d", n, len(b))
		}
		if err == nil {
			again, encErr := p.Encode(nil)
			if encErr != nil || !bytes.HasSuffix(b[:n], again) {
				t.Fatalf("% x does not round trip: % x, %v", b[:n], again, encErr)
			}
		} else if n == 0 && !errors.Is(err, ErrShort) {
			t.Fatal("error without progress")
		}
	})
}
