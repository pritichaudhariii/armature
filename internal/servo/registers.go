package servo

import "encoding/binary"

// Control-table addresses. They follow the Feetech STS layout. The state block
// runs from torque-enable to temperature so that one read returns the position
// and also the evidence of a reboot (torque off).
const (
	RegTorque   = 40
	RegGoal     = 42
	RegPosition = 56
	RegVoltage  = 62
	RegTemp     = 63
	RegCount    = 64

	StateAddr = RegTorque
	StateLen  = RegCount - RegTorque
)

// State is the decoded state block of one joint.
type State struct {
	Torque   bool
	Goal     uint16
	Position uint16
	Voltage  byte // 0.1 V
	Temp     byte // Celsius
}

func decodeState(b []byte) State {
	at := func(r int) int { return r - StateAddr }
	return State{
		Torque:   b[at(RegTorque)] == 1,
		Goal:     binary.LittleEndian.Uint16(b[at(RegGoal):]),
		Position: binary.LittleEndian.Uint16(b[at(RegPosition):]),
		Voltage:  b[at(RegVoltage)],
		Temp:     b[at(RegTemp)],
	}
}
