CC = gcc
CFLAGS = -Wall -Wextra -std=c11 -O2 -g -Iinclude
LDFLAGS = -lm

SRC = src/fieldbus_common.c \
      src/ethercat_frame.c \
      src/ethercat_esc.c \
      src/ethercat_dc.c \
      src/ethercat_coe.c \
      src/sercos_iii_frame.c \
      src/sercos_iii_phase.c \
      src/fieldbus_timing.c \
      src/frame_analysis.c

TEST_SRC = tests/test_frame_build_parse.c
TEST_BIN = test_ethercat_sercos

EXAMPLE_BINS = example_ethercat_frame example_sercos_phase example_dc_sync

DEMO_BIN = fieldbus_demo
BENCH_BIN = fieldbus_bench

.PHONY: all test examples demo bench clean run-examples run-demo run-bench

all: $(TEST_BIN) examples

$(TEST_BIN): $(SRC) $(TEST_SRC) include/*.h
	$(CC) $(CFLAGS) -o $(TEST_BIN) $(SRC) $(TEST_SRC) $(LDFLAGS)

test: $(TEST_BIN)
	./$(TEST_BIN)

examples: $(EXAMPLE_BINS)

example_ethercat_frame: examples/example_ethercat_frame.c $(SRC) include/*.h
	$(CC) $(CFLAGS) -o $@ examples/example_ethercat_frame.c $(SRC) $(LDFLAGS)

example_sercos_phase: examples/example_sercos_phase.c $(SRC) include/*.h
	$(CC) $(CFLAGS) -o $@ examples/example_sercos_phase.c $(SRC) $(LDFLAGS)

example_dc_sync: examples/example_dc_sync.c $(SRC) include/*.h
	$(CC) $(CFLAGS) -o $@ examples/example_dc_sync.c $(SRC) $(LDFLAGS)

run-examples: examples
	./example_ethercat_frame
	./example_sercos_phase
	./example_dc_sync

demo: $(DEMO_BIN)

$(DEMO_BIN): demos/fieldbus_demo.c $(SRC) include/*.h
	$(CC) $(CFLAGS) -o $(DEMO_BIN) demos/fieldbus_demo.c $(SRC) $(LDFLAGS)

run-demo: $(DEMO_BIN)
	./$(DEMO_BIN)

bench: $(BENCH_BIN)

$(BENCH_BIN): benches/fieldbus_bench.c $(SRC) include/*.h
	$(CC) $(CFLAGS) -o $(BENCH_BIN) benches/fieldbus_bench.c $(SRC) $(LDFLAGS)

run-bench: $(BENCH_BIN)
	./$(BENCH_BIN)

clean:
	rm -f $(TEST_BIN) $(EXAMPLE_BINS) $(DEMO_BIN) $(BENCH_BIN)
	rm -f src/*.o tests/*.o
