# make             build build/sim
# make test C=mine                    build, then run every test (C: default reference)
# make run T=crooked-motor C=mine     run one test with one controller
# make plot T=crooked-motor C=mine    same, plus a CSV log and an HTML plot
# make view T=wind C=mine             same, as a 3D replay in the browser (T: default wind)
# make check       check src/physics.c against hand calculations
# make list        show tests and controllers
# make clean       delete build outputs
#
# New .c files in src/ are listed below. New ones in src/controllers/ are found
# automatically (remember to add them to src/controllers/registry.c too).

CC     ?= gcc
CFLAGS ?= -g -O2
override CFLAGS += -std=c11 -Wall -Wextra -Isrc
LDLIBS  = -lm -lrt

SRC  = src/sim_main.c src/harness.c src/tests.c src/rocket.c src/physics.c src/ShMem.c \
       $(wildcard src/controllers/*.c)
OBJ  = $(SRC:src/%.c=build/obj/%.o)

T ?=
C ?=
# make's names are case sensitive; t=calm would otherwise be ignored silently
$(foreach n,t c,$(if $(filter command,$(firstword $(origin $n))),$(error use capitals: T=test-name C=controller)))
# A controller that includes simulator headers could read the truth. Only one that
# admits it with .cheats = true may.
NO_PEEKING = for f in $(wildcard src/controllers/*.c); do \
	  if grep -qE '^[[:space:]]*\#[[:space:]]*include.*(physics|harness|rocket|ShMem)\.h' $$f \
	     && ! grep -qE '^[[:space:]]*\.cheats[[:space:]]*=[[:space:]]*true' $$f; then \
	    echo "$$f: a controller may only include controller.h, not simulator headers"; exit 1; \
	  fi; done

SIM_ARGS = $(if $(C),--controller $(C)) $(T)

build/sim: $(OBJ)
	@$(NO_PEEKING)
	$(CC) $(LDFLAGS) $^ -o $@ $(LDLIBS)

build/obj/%.o: src/%.c Makefile
	@mkdir -p $(@D)
	$(CC) $(CFLAGS) -MMD -MP -c $< -o $@

.PHONY: test run list plot view clean check
test: build/sim
	./build/sim $(if $(C),--controller $(C))

run: build/sim
	./build/sim $(SIM_ARGS)

list: build/sim
	./build/sim --list

# plots the logs even when the test fails: that is when you want them
plot: build/sim
	@test -n "$(T)" || { echo "usage: make plot T=test-name [C=controller]"; exit 2; }
	./build/sim --log $(SIM_ARGS) || test $$? -eq 1
	python3 tools/plot.py

view: T := $(or $(T),wind)
view: build/sim
	./build/sim --log $(SIM_ARGS) || test $$? -eq 1
	python3 tools/view.py

build/physics_check: tests/physics_check.c src/physics.c src/ShMem.c src/physics.h src/ShMem.h Makefile
	@mkdir -p $(@D)
	$(CC) $(CFLAGS) $(LDFLAGS) $(filter %.c,$^) -o $@ $(LDLIBS)

check: build/physics_check
	./build/physics_check

clean:
	rm -rf build/obj build/logs build/sim build/physics_check

-include $(OBJ:.o=.d)
