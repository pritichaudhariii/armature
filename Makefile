.PHONY: build test fuzz bench check proto

build:
	go build -o bin/ ./cmd/...

test:
	go vet ./...
	go test -race ./...

fuzz:
	go test -run '^$$' -fuzz FuzzDecode -fuzztime 10s ./internal/servo

bench:
	go run ./cmd/armbench -o results/bench.md

check:
	go run ./cmd/armbench -check

# Generated code is committed; run this only after editing the .proto.
proto:
	GOBIN=$(CURDIR)/bin go install google.golang.org/protobuf/cmd/protoc-gen-go@v1.36.12
	GOBIN=$(CURDIR)/bin go install google.golang.org/grpc/cmd/protoc-gen-go-grpc@v1.6.2
	PATH="$(CURDIR)/bin:$$PATH" uvx --python 3.12 --from grpcio-tools python -m grpc_tools.protoc -I proto \
		--go_out=proto --go_opt=paths=source_relative \
		--go-grpc_out=proto --go-grpc_opt=paths=source_relative armature/v1/arm.proto
