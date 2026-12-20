# Thin wrappers around scripts/. The scripts are the interface; see README.md.
# Run inside the toolchain environment (sumo-project container).

.PHONY: check build run clean

check:
	scripts/environment_check.sh

build:
ifndef REQUEST
	$(error REQUEST is not set. Usage: make build REQUEST=path/to/request.json)
endif
	scripts/build.sh --request $(REQUEST)

run: build
	scripts/run.sh --request $(REQUEST)

clean:
	scripts/clean.sh
