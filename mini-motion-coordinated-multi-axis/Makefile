# ============================================================================
# Makefile for mini-motion-coordinated-multi-axis
# ============================================================================

CC       := gcc
CFLAGS   := -Wall -Wextra -Wno-unused-parameter -Wno-unused-variable -Wno-unused-function -O2 -std=c11
LDFLAGS  := -lm
INCLUDES := -I./include

SRC_DIR  := src
TST_DIR  := tests
EXM_DIR  := examples
BLD_DIR  := build

SRCS = src/maxis_coord.c src/maxis_kinematics.c src/maxis_trajectory.c src/maxis_interpolation.c src/maxis_sync.c src/maxis_path_planning.c
OBJS = build/maxis_coord.o build/maxis_kinematics.o build/maxis_trajectory.o build/maxis_interpolation.o build/maxis_sync.o build/maxis_path_planning.o

TESTS = tests/test_maxis_coord tests/test_maxis_kinematics tests/test_maxis_trajectory tests/test_maxis_interpolation tests/test_maxis_sync tests/test_maxis_path_planning
EXAMPLES = examples/example_xy_table_circle examples/example_scara_pick_place examples/example_cnc_contouring

.PHONY: all test examples clean count check

all: test examples

build:
	mkdir -p build

build/%.o: src/%.c | build
	$(CC) $(CFLAGS) $(INCLUDES) -c $< -o $@

tests/test_maxis_coord: tests/test_maxis_coord.c $(OBJS)
	$(CC) $(CFLAGS) $(INCLUDES) tests/test_maxis_coord.c $(OBJS) -o $@ $(LDFLAGS)

tests/test_maxis_kinematics: tests/test_maxis_kinematics.c $(OBJS)
	$(CC) $(CFLAGS) $(INCLUDES) tests/test_maxis_kinematics.c $(OBJS) -o $@ $(LDFLAGS)

tests/test_maxis_trajectory: tests/test_maxis_trajectory.c $(OBJS)
	$(CC) $(CFLAGS) $(INCLUDES) tests/test_maxis_trajectory.c $(OBJS) -o $@ $(LDFLAGS)

tests/test_maxis_interpolation: tests/test_maxis_interpolation.c $(OBJS)
	$(CC) $(CFLAGS) $(INCLUDES) tests/test_maxis_interpolation.c $(OBJS) -o $@ $(LDFLAGS)

tests/test_maxis_sync: tests/test_maxis_sync.c $(OBJS)
	$(CC) $(CFLAGS) $(INCLUDES) tests/test_maxis_sync.c $(OBJS) -o $@ $(LDFLAGS)

tests/test_maxis_path_planning: tests/test_maxis_path_planning.c $(OBJS)
	$(CC) $(CFLAGS) $(INCLUDES) tests/test_maxis_path_planning.c $(OBJS) -o $@ $(LDFLAGS)

test: $(TESTS)
	@echo ============================================
	@echo   Running Multi-Axis Coordinated Motion Tests
	@echo ============================================
	./tests/test_maxis_coord
	./tests/test_maxis_kinematics
	./tests/test_maxis_trajectory
	./tests/test_maxis_interpolation
	./tests/test_maxis_sync
	./tests/test_maxis_path_planning
	@echo All tests passed.

examples/example_xy_table_circle: examples/example_xy_table_circle.c $(OBJS)
	$(CC) $(CFLAGS) $(INCLUDES) examples/example_xy_table_circle.c $(OBJS) -o $@ $(LDFLAGS)

examples/example_scara_pick_place: examples/example_scara_pick_place.c $(OBJS)
	$(CC) $(CFLAGS) $(INCLUDES) examples/example_scara_pick_place.c $(OBJS) -o $@ $(LDFLAGS)

examples/example_cnc_contouring: examples/example_cnc_contouring.c $(OBJS)
	$(CC) $(CFLAGS) $(INCLUDES) examples/example_cnc_contouring.c $(OBJS) -o $@ $(LDFLAGS)

examples: $(EXAMPLES)

count:
	@echo include/ lines:
	@wc -l include/*.h
	@echo src/ lines:
	@wc -l src/*.c
	@echo src/ lines:
	@wc -l src/*.lean
	@echo Total:
	@find include/ src/ -type f -name "*.h" -o -name "*.c" | xargs cat | wc -l

check:
	@echo "Safety scan..."
	@grep -rn "_fn[0-9]" --include="*.c" --include="*.h" . ; true
	@grep -rn "_aux[0-9]" --include="*.c" --include="*.h" . ; true
	@grep -rn "TODO" --include="*.c" --include="*.h" . ; true
	@echo "Safety scan complete."

clean:
	rm -rf build/*.o
	rm -f tests/test_maxis_coord tests/test_maxis_kinematics tests/test_maxis_trajectory tests/test_maxis_interpolation tests/test_maxis_sync tests/test_maxis_path_planning
	rm -f examples/example_xy_table_circle examples/example_scara_pick_place examples/example_cnc_contouring
	@echo Cleaned.