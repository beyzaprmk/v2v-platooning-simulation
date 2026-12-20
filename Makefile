# Thin wrappers around scripts/. The scripts are the interface; see README.md.
# Run inside the toolchain environment (sumo-project container).

SCENARIO ?= SCN-001
SEED ?= 0

.PHONY: check build run clean

check:
	scripts/environment_check.sh

build:
	scripts/build.sh $(SCENARIO)

run: build
	scripts/run.sh --scenario $(SCENARIO) --seed $(SEED) $(if $(OUTPUT_DIR),--output-dir $(OUTPUT_DIR),)

clean:
	scripts/clean.sh
