# ============================================================================
# Makefile for mini-motion-profile-trapezoidal-scurve
# ============================================================================

CC       := gcc
CFLAGS   := -Wall -Wextra -Wno-unused-parameter -Wno-unused-variable -Wno-unused-function -O2 -std=c11
LDFLAGS  := -lm
INCLUDES := -I./include

SRC_DIR  := src
TST_DIR  := tests
EXM_DIR  := examples
BLD_DIR  := build

OBJS := $(BLD_DIR)/profile_types.o \
        $(BLD_DIR)/motion_constraints.o \
        $(BLD_DIR)/trapezoidal_profile.o \
        $(BLD_DIR)/scurve_profile.o \
        $(BLD_DIR)/profile_generator.o \
        $(BLD_DIR)/profile_advanced.o

TESTS := $(TST_DIR)/test_trapezoidal \
         $(TST_DIR)/test_scurve \
         $(TST_DIR)/test_motion_profile

EXAMPLES := $(EXM_DIR)/example_cnc_point_to_point \
            $(EXM_DIR)/example_servo_positioning \
            $(EXM_DIR)/example_multi_axis_robot

.PHONY: all test examples clean count check

all: test examples

$(BLD_DIR):
	mkdir -p $(BLD_DIR)

$(BLD_DIR)/%.o: $(SRC_DIR)/%.c | $(BLD_DIR)
	$(CC) $(CFLAGS) $(INCLUDES) -c $< -o $@

$(TST_DIR)/test_trapezoidal: $(TST_DIR)/test_trapezoidal.c $(OBJS)
	$(CC) $(CFLAGS) $(INCLUDES) $(TST_DIR)/test_trapezoidal.c $(OBJS) -o $@ $(LDFLAGS)

$(TST_DIR)/test_scurve: $(TST_DIR)/test_scurve.c $(OBJS)
	$(CC) $(CFLAGS) $(INCLUDES) $(TST_DIR)/test_scurve.c $(OBJS) -o $@ $(LDFLAGS)

$(TST_DIR)/test_motion_profile: $(TST_DIR)/test_motion_profile.c $(OBJS)
	$(CC) $(CFLAGS) $(INCLUDES) $(TST_DIR)/test_motion_profile.c $(OBJS) -o $@ $(LDFLAGS)

test: $(TESTS)
	@echo "============================================"
	@echo "  Motion Profile Test Suite"
	@echo "============================================"
	./$(TST_DIR)/test_trapezoidal
	./$(TST_DIR)/test_scurve
	./$(TST_DIR)/test_motion_profile
	@echo "All tests passed."

$(EXM_DIR)/example_cnc_point_to_point: $(EXM_DIR)/example_cnc_point_to_point.c $(OBJS)
	$(CC) $(CFLAGS) $(INCLUDES) $(EXM_DIR)/example_cnc_point_to_point.c $(OBJS) -o $@ $(LDFLAGS)

$(EXM_DIR)/example_servo_positioning: $(EXM_DIR)/example_servo_positioning.c $(OBJS)
	$(CC) $(CFLAGS) $(INCLUDES) $(EXM_DIR)/example_servo_positioning.c $(OBJS) -o $@ $(LDFLAGS)

$(EXM_DIR)/example_multi_axis_robot: $(EXM_DIR)/example_multi_axis_robot.c $(OBJS)
	$(CC) $(CFLAGS) $(INCLUDES) $(EXM_DIR)/example_multi_axis_robot.c $(OBJS) -o $@ $(LDFLAGS)

examples: $(EXAMPLES)

count:
	@echo "include/ lines:"
	@wc -l include/*.h
	@echo "src/ lines (.c):"
	@wc -l src/*.c
	@echo "src/ lines (.lean):"
	@wc -l src/*.lean

check:
	@echo "=== Safety Scan ==="
	@grep -rn "_fn[0-9]" --include="*.c" --include="*.h" . || true
	@grep -rn "_aux[0-9]" --include="*.c" --include="*.h" . || true
	@grep -rn "TODO\|FIXME\|placeholder\|stub" --include="*.c" --include="*.h" . || true
	@grep -rn "\bsorry\b" --include="*.lean" . || true
	@echo "Safety scan complete."

clean:
	rm -rf $(BLD_DIR)/*.o
	rm -f $(TST_DIR)/test_trapezoidal $(TST_DIR)/test_scurve $(TST_DIR)/test_motion_profile
	rm -f $(EXM_DIR)/example_cnc_point_to_point $(EXM_DIR)/example_servo_positioning $(EXM_DIR)/example_multi_axis_robot
	@echo "Cleaned."
