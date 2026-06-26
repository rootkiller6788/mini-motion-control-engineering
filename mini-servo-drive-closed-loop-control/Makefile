CC = gcc
CFLAGS = -Wall -Wextra -std=c11 -O2 -g
INCLUDES = -Iinclude
LDFLAGS = -lm

SRCDIR = src
INCDIR = include
TESTDIR = tests
EXAMPLEDIR = examples
BUILDDIR = build

SRCS = $(wildcard $(SRCDIR)/*.c)
OBJS = $(patsubst $(SRCDIR)/%.c, $(BUILDDIR)/%.o, $(SRCS))

.PHONY: all lib test examples clean rebuild lines

all: lib

$(BUILDDIR):
	mkdir -p $(BUILDDIR)

$(BUILDDIR)/%.o: $(SRCDIR)/%.c | $(BUILDDIR)
	$(CC) $(CFLAGS) $(INCLUDES) -c $< -o $@

$(BUILDDIR)/libservo.a: $(OBJS)
	ar rcs $@ $^

lib: $(BUILDDIR)/libservo.a

test: lib $(TESTDIR)/test_servo.c
	$(CC) $(CFLAGS) $(INCLUDES) $(TESTDIR)/test_servo.c -L$(BUILDDIR) -lservo $(LDFLAGS) -o $(BUILDDIR)/test_servo
	./$(BUILDDIR)/test_servo

examples: lib $(EXAMPLEDIR)/example_position.c $(EXAMPLEDIR)/example_velocity_tracking.c $(EXAMPLEDIR)/example_resonance_suppression.c
	$(CC) -Wall -std=c11 -O2 -g $(INCLUDES) $(EXAMPLEDIR)/example_position.c -L$(BUILDDIR) -lservo $(LDFLAGS) -o $(BUILDDIR)/example_position
	$(CC) -Wall -std=c11 -O2 -g $(INCLUDES) $(EXAMPLEDIR)/example_velocity_tracking.c -L$(BUILDDIR) -lservo $(LDFLAGS) -o $(BUILDDIR)/example_velocity
	$(CC) -Wall -std=c11 -O2 -g $(INCLUDES) $(EXAMPLEDIR)/example_resonance_suppression.c -L$(BUILDDIR) -lservo $(LDFLAGS) -o $(BUILDDIR)/example_resonance

lines:
	@echo "include/ lines: $$(cat $(INCDIR)/*.h | wc -l)"
	@echo "src/ lines:     $$(cat $(SRCDIR)/*.c | wc -l)"
	@echo "Total:          $$(cat $(INCDIR)/*.h $(SRCDIR)/*.c | wc -l)"

clean:
	rm -rf $(BUILDDIR)

rebuild: clean all test
