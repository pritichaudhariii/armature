// Command armctl is a small client: armctl state|clear|halt|move r1 r2 ...
package main

import (
	"context"
	"errors"
	"flag"
	"fmt"
	"log"
	"strconv"
	"time"

	"google.golang.org/grpc"
	"google.golang.org/grpc/credentials/insecure"

	pb "github.com/pritichaudhariii/armature/proto/armature/v1"
)

func main() {
	addr := flag.String("addr", "127.0.0.1:50051", "server address")
	flag.Parse()
	if err := run(*addr, flag.Args()); err != nil {
		log.Fatal(err)
	}
}

func run(addr string, args []string) error {
	if len(args) == 0 {
		return errors.New("usage: armctl state|clear|halt|move r1 r2 r3 r4 r5 r6")
	}
	conn, err := grpc.NewClient(addr, grpc.WithTransportCredentials(insecure.NewCredentials()))
	if err != nil {
		return err
	}
	defer conn.Close()
	c := pb.NewArmClient(conn)
	ctx, cancel := context.WithTimeout(context.Background(), time.Minute)
	defer cancel()
	switch args[0] {
	case "state":
		st, err := c.StreamState(ctx, &pb.StreamStateRequest{})
		if err != nil {
			return err
		}
		s, err := st.Recv()
		if err != nil {
			return err
		}
		show(s)
		return nil
	case "clear":
		_, err = c.ClearFault(ctx, &pb.ClearFaultRequest{})
		return err
	case "halt":
		_, err = c.Halt(ctx, &pb.HaltRequest{})
		return err
	case "move":
		return move(ctx, c, args[1:])
	}
	return fmt.Errorf("unknown command %q", args[0])
}

// move renews the lease while it watches, and returns when the arm stops.
func move(ctx context.Context, c pb.ArmClient, args []string) error {
	req := &pb.MoveToRequest{LeaseMs: 500}
	for _, a := range args {
		r, err := strconv.ParseFloat(a, 64)
		if err != nil {
			return err
		}
		req.PositionRad = append(req.PositionRad, r)
	}
	r, err := c.MoveTo(ctx, req)
	if err != nil {
		return err
	}
	fmt.Printf("moving for %.2f s\n", r.DurationSeconds)
	st, err := c.StreamState(ctx, &pb.StreamStateRequest{})
	if err != nil {
		return err
	}
	var renewed time.Time
	seen := false
	for {
		s, err := st.Recv()
		if err != nil {
			return err
		}
		// The first states can predate the move.
		seen = seen || s.Mode == pb.Mode_MODE_MOVING
		if s.Mode == pb.Mode_MODE_HALTED || (seen && s.Mode == pb.Mode_MODE_IDLE) {
			show(s)
			if s.Mode == pb.Mode_MODE_HALTED {
				return fmt.Errorf("arm halted: %s", s.HaltReason)
			}
			return nil
		}
		if time.Since(renewed) > 100*time.Millisecond {
			if _, err := c.Heartbeat(ctx, &pb.HeartbeatRequest{}); err != nil {
				return err
			}
			renewed = time.Now()
		}
	}
}

func show(s *pb.State) {
	fmt.Printf("cycle %d %v %s\n", s.Cycle, s.Mode, s.HaltReason)
	for _, j := range s.Joints {
		fmt.Printf("  joint %d at %+.3f rad, goal %+.3f, torque %v, fresh %v\n",
			j.Id, j.PositionRad, j.GoalRad, j.TorqueOn, j.Fresh)
	}
}
