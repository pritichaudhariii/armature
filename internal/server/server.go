// Package server exposes the controller over gRPC and Prometheus text metrics.
package server

import (
	"context"
	"errors"
	"fmt"
	"net/http"
	"time"

	"google.golang.org/grpc/codes"
	"google.golang.org/grpc/status"

	"github.com/pritichaudhariii/armature/internal/arm"
	pb "github.com/pritichaudhariii/armature/proto/armature/v1"
)

const (
	defaultLease = 500 * time.Millisecond
	maxLease     = 5 * time.Second
)

type Server struct {
	pb.UnimplementedArmServer
	c      *arm.Controller
	period time.Duration // StreamState polling period
}

func New(c *arm.Controller, streamPeriod time.Duration) *Server {
	return &Server{c: c, period: streamPeriod}
}

func toProto(s arm.Snapshot) *pb.State {
	out := &pb.State{Cycle: s.Cycle, HaltReason: string(s.Reason)}
	switch s.Mode {
	case arm.Halted:
		out.Mode = pb.Mode_MODE_HALTED
	case arm.Idle:
		out.Mode = pb.Mode_MODE_IDLE
	case arm.Moving:
		out.Mode = pb.Mode_MODE_MOVING
	}
	for _, j := range s.Joints {
		out.Joints = append(out.Joints, &pb.Joint{Id: uint32(j.ID), PositionRad: j.Position,
			GoalRad: j.Goal, TorqueOn: j.TorqueOn, Fresh: j.Fresh})
	}
	return out
}

// StreamState polls snapshots, so a client that stops reading blocks only its
// own goroutine in Send, never the control loop.
func (s *Server) StreamState(_ *pb.StreamStateRequest, st pb.Arm_StreamStateServer) error {
	tick := time.NewTicker(s.period)
	defer tick.Stop()
	var last uint64
	for {
		if snap := s.c.Snapshot(); snap.Cycle != last {
			last = snap.Cycle
			if err := st.Send(toProto(snap)); err != nil {
				return err
			}
		}
		select {
		case <-st.Context().Done():
			return status.FromContextError(st.Context().Err()).Err()
		case <-tick.C:
		}
	}
}

func (s *Server) MoveTo(_ context.Context, r *pb.MoveToRequest) (*pb.MoveToResponse, error) {
	lease := time.Duration(r.GetLeaseMs()) * time.Millisecond
	if lease == 0 {
		lease = defaultLease
	}
	if lease > maxLease {
		return nil, status.Errorf(codes.InvalidArgument, "lease above %v", maxLease)
	}
	d, err := s.c.MoveTo(r.GetPositionRad(), lease)
	if err != nil {
		return nil, toStatus(err)
	}
	return &pb.MoveToResponse{DurationSeconds: d.Seconds()}, nil
}

func (s *Server) Heartbeat(context.Context, *pb.HeartbeatRequest) (*pb.HeartbeatResponse, error) {
	s.c.Heartbeat()
	return &pb.HeartbeatResponse{}, nil
}

func (s *Server) Halt(context.Context, *pb.HaltRequest) (*pb.HaltResponse, error) {
	s.c.Halt()
	return &pb.HaltResponse{}, nil
}

func (s *Server) ClearFault(ctx context.Context, _ *pb.ClearFaultRequest) (*pb.ClearFaultResponse, error) {
	select {
	case err := <-s.c.ClearFault():
		if err != nil {
			return nil, toStatus(err)
		}
		return &pb.ClearFaultResponse{}, nil
	case <-ctx.Done():
		return nil, status.FromContextError(ctx.Err()).Err()
	}
}

func toStatus(err error) error {
	code := codes.Unavailable
	switch {
	case errors.Is(err, arm.ErrLimits):
		code = codes.InvalidArgument
	case errors.Is(err, arm.ErrHalted), errors.Is(err, arm.ErrBusy), errors.Is(err, arm.ErrNotReady):
		code = codes.FailedPrecondition
	}
	return status.Error(code, err.Error())
}

// Metrics serves the Prometheus text format.
func (s *Server) Metrics(w http.ResponseWriter, _ *http.Request) {
	snap := s.c.Snapshot()
	w.Header().Set("Content-Type", "text/plain; version=0.0.4")
	put := func(name, kind string, v any) {
		fmt.Fprintf(w, "# TYPE %s %s\n%s %v\n", name, kind, name, v)
	}
	halted := 0
	if snap.Mode == arm.Halted {
		halted = 1
	}
	put("armature_cycles_total", "counter", snap.Cycle)
	put("armature_cycle_overruns_total", "counter", snap.Overruns)
	put("armature_bus_errors_total", "counter", snap.BusErrs)
	put("armature_cycle_io_seconds", "gauge", snap.LastIO.Seconds())
	put("armature_halted", "gauge", halted)
}
