GO ?= go
.PHONY: all test blendorder

all: test

test:
	$(GO) vet ./...
	$(GO) test ./...

# Reproduce the weight-normalisation ordering measurements.
blendorder:
	$(GO) run ./cmd/blendorder
