// Command armature serves the arm controller on a simulated servo bus.
package main

import (
	"context"
	"errors"
	"flag"
	"log"
	"net"
	"net/http"
	"os/signal"
	"syscall"
	"time"

	"google.golang.org/grpc"
	"google.golang.org/grpc/reflection"

	"github.com/pritichaudhariii/armature/internal/arm"
	"github.com/pritichaudhariii/armature/internal/clock"
	"github.com/pritichaudhariii/armature/internal/server"
	"github.com/pritichaudhariii/armature/internal/servo"
	"github.com/pritichaudhariii/armature/internal/simbus"
	pb "github.com/pritichaudhariii/armature/proto/armature/v1"
)

func main() {
	if err := run(); err != nil {
		log.Fatal(err)
	}
}

func run() error {
	// Loopback by default: the API has no authentication.
	addr := flag.String("grpc", "127.0.0.1:50051", "gRPC listen address")
	metrics := flag.String("metrics", "127.0.0.1:9109", "metrics listen address")
	io := flag.String("io", string(arm.Sync), "bus access: per-joint or sync")
	brownout := flag.Duration("brownout", 0, "reboot simulated joint 3 after this long (0 = never)")
	flag.Parse()

	ctx, stop := signal.NotifyContext(context.Background(), syscall.SIGINT, syscall.SIGTERM)
	defer stop()

	cfg := arm.DefaultConfig()
	cfg.IO = arm.IOMode(*io)
	clk := clock.NewReal()
	bus := simbus.New(clk, simbus.DefaultTiming(), 1, cfg.IDs, 2048)
	c, err := arm.New(cfg, servo.NewMaster(bus, 12*time.Millisecond, clk.Now), clk)
	if err != nil {
		return err
	}
	l, err := net.Listen("tcp", *addr)
	if err != nil {
		return err
	}
	s := server.New(c, 2*cfg.Period)
	g := grpc.NewServer()
	pb.RegisterArmServer(g, s)
	reflection.Register(g)

	mux := http.NewServeMux()
	mux.HandleFunc("/metrics", s.Metrics)
	hs := &http.Server{Addr: *metrics, Handler: mux, ReadHeaderTimeout: 5 * time.Second}

	loopDone := make(chan struct{})
	go func() { defer close(loopDone); c.Run(ctx) }()
	if *brownout > 0 {
		time.AfterFunc(*brownout, func() { log.Print("simulated brown-out on joint 3"); bus.BrownOut(3, 0) })
	}
	failed := make(chan error, 2)
	go func() { failed <- g.Serve(l) }()
	go func() {
		if err := hs.ListenAndServe(); !errors.Is(err, http.ErrServerClosed) {
			failed <- err
		}
	}()
	log.Printf("simulated arm, io=%s, grpc %s, metrics http://%s/metrics", cfg.IO, *addr, *metrics)

	select {
	case <-ctx.Done():
		err = nil
	case err = <-failed:
		stop()
	}
	g.Stop() // streams never end by themselves, so a graceful stop would hang
	_ = hs.Close()
	<-loopDone
	return err
}
