
setup:
	sudo apt-get update && sudo apt-get install -y libnlopt-dev

viamboatbase: *.go cmd/module/*.go
	go build -o viamboatbase cmd/module/cmd.go

test:
	go test

lint:
	gofmt -w -s .

module: viamboatbase
	tar czf module.tar.gz viamboatbase meta.json first_run.sh
