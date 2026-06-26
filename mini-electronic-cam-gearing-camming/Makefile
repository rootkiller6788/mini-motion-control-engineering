# ============================================================================
# Makefile for mini-electronic-cam-gearing-camming
# Part of mini-control-engineering-practice
# Submodule of 16. mini-motion-control-engineering
# ============================================================================

CC = gcc
CFLAGS = -Wall -Wextra -std=c11 -O2 -g -Iinclude
LDFLAGS = -lm

SRC = src/ecam_curves.c       src/ecam_gearing.c       src/ecam_camming.c       src/ecam_sync.c       src/ecam_plcopen.c       src/ecam_analysis.c       src/ecam_feedforward.c

TEST_SRC = tests/test_ecam.c
TEST_BIN = test_ecam

EXAMPLE_BINS = example_flying_shear example_pick_place example_gear_ratio_switch

.PHONY: all test examples clean run-examples check

all: $(TEST_BIN) examples

$(TEST_BIN): $(SRC) $(TEST_SRC) include/*.h
	$(CC) $(CFLAGS) -o $(TEST_BIN) $(SRC) $(TEST_SRC) $(LDFLAGS)

test: $(TEST_BIN)
	./$(TEST_BIN)

examples: $(EXAMPLE_BINS)

example_flying_shear: examples/example_flying_shear.c $(SRC) include/*.h
	$(CC) $(CFLAGS) -o example_flying_shear examples/example_flying_shear.c $(SRC) $(LDFLAGS)

example_pick_place: examples/example_pick_place.c $(SRC) include/*.h
	$(CC) $(CFLAGS) -o example_pick_place examples/example_pick_place.c $(SRC) $(LDFLAGS)

example_gear_ratio_switch: examples/example_gear_ratio_switch.c $(SRC) include/*.h
	$(CC) $(CFLAGS) -o example_gear_ratio_switch examples/example_gear_ratio_switch.c $(SRC) $(LDFLAGS)

run-examples: examples
	./example_flying_shear
	./example_pick_place
	./example_gear_ratio_switch

# Safety checks per SKILL.md section 10
check:
	@echo "=== Filler Pattern Scan ==="
	@grep -rn "_fn" --include="*.c" --include="*.h" . | grep -E "_fn[0-9]" || true
	@grep -rn "_aux" --include="*.c" --include="*.h" . | grep -E "_aux[0-9]" || true
	@grep -rn "_ext" --include="*.c" --include="*.h" . | grep -E "_ext[0-9]" || true
	@grep -rn "algorithm variant" --include="*.c" . || true
	@grep -rn "auxiliary function" --include="*.c" . || true
	@grep -rn "extension point" --include="*.c" . || true
	@grep -rn "supplemental assert" --include="*.c" . || true
	@grep -rn "by trivial" --include="*.lean" . || true
	@grep -rn "sorry" --include="*.lean" . || true
	@grep -rn "traceability_matrix.*:=\s*\[\]" --include="*.lean" . || true
	@echo "=== Stub Detection (<200 byte .c files) ==="
	@find . -name "*.c" -size -200c -exec echo "SUSPECT: {}" \;
	@echo "=== TODO/FIXME/stub/placeholder Scan ==="
	@grep -rn "TODO\|FIXME\|stub\|placeholder" --include="*.c" --include="*.h" --include="*.lean" . || true
	@echo "=== Line Count (include/ + src/) ==="
	@echo -n "Total lines: "
	@find . \( -path "*/include/*.h" -o -path "*/src/*.c" -o -path "*/src/*.lean" \) -exec cat {} + | wc -l

clean:
	rm -f $(TEST_BIN) $(EXAMPLE_BINS)
	rm -f src/*.o tests/*.o tests/*.exe
