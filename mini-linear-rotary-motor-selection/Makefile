CC = gcc
CFLAGS = -Wall -Wextra -std=c11 -O2 -g -Iinclude
LDFLAGS = -lm

SRC = src/motion_profile.c src/motor_dynamics.c src/motor_sizing.c src/thermal_model.c src/motor_catalog.c src/motor_selection.c src/motor_analysis.c
TEST_SRC = tests/test_motor_selection.c
TEST_BIN = test_motor_selection

EXAMPLE_BINS = example_conveyor_motor example_ball_screw_stage example_direct_drive

.PHONY: all test examples clean run-examples check

all: $(TEST_BIN) examples

$(TEST_BIN): $(SRC) $(TEST_SRC) include/*.h
	$(CC) $(CFLAGS) -o $(TEST_BIN) $(SRC) $(TEST_SRC) $(LDFLAGS)

test: $(TEST_BIN)
	./$(TEST_BIN)

examples: $(EXAMPLE_BINS)

example_conveyor_motor: examples/example_conveyor_motor.c $(SRC) include/*.h
	$(CC) $(CFLAGS) -o $@ examples/example_conveyor_motor.c $(SRC) $(LDFLAGS)

example_ball_screw_stage: examples/example_ball_screw_stage.c $(SRC) include/*.h
	$(CC) $(CFLAGS) -o $@ examples/example_ball_screw_stage.c $(SRC) $(LDFLAGS)

example_direct_drive: examples/example_direct_drive.c $(SRC) include/*.h
	$(CC) $(CFLAGS) -o $@ examples/example_direct_drive.c $(SRC) $(LDFLAGS)

run-examples: examples
	./example_conveyor_motor
	./example_ball_screw_stage
	./example_direct_drive

check:
	@echo Filler Pattern Scan
	@grep -rn _fn --include=*.c --include=*.h . | grep -E _fn[0-9] || true
	@grep -rn _aux --include=*.c --include=*.h . | grep -E _aux[0-9] || true
	@echo Line Count include src
	@find . -path */include/*.h -o -path */src/*.c -o -path */src/*.lean | xargs cat | wc -l
	@echo TODO FIXME stub placeholder scan
	@grep -rn TODO\|FIXME\|stub\|placeholder --include=*.c --include=*.h --include=*.lean . || true

clean:
	rm -f $(TEST_BIN) $(EXAMPLE_BINS)
	rm -f src/*.o tests/*.o tests/*.exe
