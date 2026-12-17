package server

import (
	"context"
	"net"
	"net/http/httptest"
	"strings"
	"testing"
	"time"

	"google.golang.org/grpc"
	"google.golang.org/grpc/codes"
	"google.golang.org/grpc/credentials/insecure"
	"google.golang.org/grpc/status"
	"google.golang.org/grpc/test/bufconn"

	"github.com/pritichaudhariii/armature/internal/arm"
	"github.com/pritichaudhariii/armature/internal/clock"
	"github.com/pritichaudhariii/armature/internal/servo"
	"github.com/pritichaudhariii/armature/internal/simbus"
	pb "github.com/pritichaudhariii/armature/proto/armature/v1"
)

// Runs the real loop goroutine on wall time behind a real gRPC connection.
func TestAPI(t *testing.T) {
	ctx, cancel := context.WithTimeout(context.Background(), 20*time.Second)
	defer cancel()
	cfg := arm.DefaultConfig()
	clk := clock.NewReal()
	bus := simbus.New(clk, simbus.DefaultTiming(), 1, cfg.IDs, 2048)
	// A generous timeout: a busy CI machine must not look like a dead servo.
	c, err := arm.New(cfg, servo.NewMaster(bus, time.Second, clk.Now), clk)
	if err != nil {
		t.Fatal(err)
	}
	loopCtx, stopLoop := context.WithCancel(ctx)
	loopDone := make(chan struct{})
	go func() { defer close(loopDone); c.Run(loopCtx) }()
	defer func() { stopLoop(); <-loopDone }()

	l := bufconn.Listen(1 << 16)
	g := grpc.NewServer()
	srv := New(c, cfg.Period)
	pb.RegisterArmServer(g, srv)
	go func() { _ = g.Serve(l) }()
	defer g.Stop()
	conn, err := grpc.NewClient("passthrough:///arm", grpc.WithTransportCredentials(insecure.NewCredentials()),
		grpc.WithContextDialer(func(context.Context, string) (net.Conn, error) { return l.Dial() }))
	if err != nil {
		t.Fatal(err)
	}
	defer conn.Close()
	cl := pb.NewArmClient(conn)

	target := []float64{0.2, 0.2, 0.2, 0.2, 0.2, 0.2}
	_, err = cl.MoveTo(ctx, &pb.MoveToRequest{PositionRad: target})
	if status.Code(err) != codes.FailedPrecondition {
		t.Fatalf("move before clear: %v", err)
	}
	if _, err := cl.ClearFault(ctx, &pb.ClearFaultRequest{}); err != nil {
		t.Fatal(err)
	}
	_, err = cl.MoveTo(ctx, &pb.MoveToRequest{PositionRad: []float64{9, 0, 0, 0, 0, 0}})
	if status.Code(err) != codes.InvalidArgument {
		t.Fatalf("move outside limits: %v", err)
	}

	// This stream is opened and never read: it must not slow the loop.
	if _, err := cl.StreamState(ctx, &pb.StreamStateRequest{}); err != nil {
		t.Fatal(err)
	}
	if _, err := cl.MoveTo(ctx, &pb.MoveToRequest{PositionRad: target, LeaseMs: 2000}); err != nil {
		t.Fatal(err)
	}
	st, err := cl.StreamState(ctx, &pb.StreamStateRequest{})
	if err != nil {
		t.Fatal(err)
	}
	waitFor := func(mode pb.Mode) *pb.State {
		t.Helper()
		for {
			s, err := st.Recv()
			if err != nil {
				t.Fatal(err)
			}
			if s.Mode == mode {
				return s
			}
		}
	}
	waitFor(pb.Mode_MODE_MOVING)
	waitFor(pb.Mode_MODE_IDLE)

	bus.BrownOut(4, 0)
	if s := waitFor(pb.Mode_MODE_HALTED); s.HaltReason != string(arm.ServoReset) {
		t.Fatalf("halt reason %q", s.HaltReason)
	}
	rec := httptest.NewRecorder()
	srv.Metrics(rec, nil)
	if !strings.Contains(rec.Body.String(), "armature_halted 1\n") {
		t.Errorf("metrics:\n%s", rec.Body)
	}
}
