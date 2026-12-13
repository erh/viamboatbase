
# The module is pure Go, so it builds without cgo into a static binary and
# cross-compiles with GOOS/GOARCH alone (e.g. `GOARCH=arm64 make module`).
viamboatbase: *.go cmd/module/*.go go.mod go.sum
	CGO_ENABLED=0 go build -trimpath -ldflags "-s -w" -o viamboatbase ./cmd/module

test:
	go test .

lint:
	gofmt -w -s .

module: viamboatbase
	tar czf module.tar.gz viamboatbase meta.json
