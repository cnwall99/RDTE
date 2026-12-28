#!/bin/sh
set -e
cd "$(dirname "$0")"

gcc -std=c11 -Wall -Wextra -g sim_main.c physics.c ShMem.c -o sim -lm -lrt
./sim