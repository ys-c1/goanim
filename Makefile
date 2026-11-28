GO ?= go
.PHONY: all test drift

all: test

test:
	$(GO) vet ./...
	$(GO) test ./...

drift:
	$(GO) run ./cmd/goanim-drift -bits 12 -nmax 100
