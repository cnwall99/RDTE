#!/bin/sh
# Builds the simulator and runs every test. Same as `make test` in the top folder.
set -e
cd "$(dirname "$0")/.."

make
./build/sim "$@"
