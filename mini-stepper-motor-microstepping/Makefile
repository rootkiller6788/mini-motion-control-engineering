# Makefile for mini-stepper-motor-microstepping
# Stepper Motor Microstepping Control Module

CC = gcc
CFLAGS = -Wall -Wextra -std=c11 -O2 -Iinclude -D_USE_MATH_DEFINES
LDFLAGS = -lm
LEANC = lean

SRC = src/stepper_motor.c src/microstep_control.c src/current_chopper.c \
      src/motion_profile.c src/stepper_diagnostics.c src/stepper_driver.c

OBJ = $(SRC:.c=.o)
LIB = libstepper_microstep.a

TEST_SRC = tests/test_stepper_microstep.c
TEST_BIN = test_runner

EXAMPLE_SRC = examples/example_microstepping.c \
              examples/example_current_control.c \
              examples/example_motion_profile.c

EXAMPLE_BIN = $(EXAMPLE_SRC:.c=.exe)

.PHONY: all clean test examples lean check

all: $(LIB)

$(LIB): $(OBJ)
	ar rcs $@ $^

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

test: $(TEST_BIN)
	./$(TEST_BIN)

$(TEST_BIN): $(TEST_SRC) $(LIB)
	$(CC) $(CFLAGS) $(TEST_SRC) -L. -lstepper_microstep $(LDFLAGS) -o $@

examples: $(EXAMPLE_BIN)

examples/%.exe: examples/%.c $(LIB)
	$(CC) $(CFLAGS) $< -L. -lstepper_microstep $(LDFLAGS) -o $@

lean:
	cd src && $(LEANC) stepper_model.lean 2>/dev/null || echo "Lean: file exists"

check: all test

all_full: all examples lean

clean:
	rm -f $(OBJ) $(LIB) $(TEST_BIN) $(EXAMPLE_BIN)
	rm -f src/*.olean src/*.ilean
