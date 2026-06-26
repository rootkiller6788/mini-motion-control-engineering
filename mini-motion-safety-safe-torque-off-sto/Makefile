CC = gcc
CFLAGS = -Wall -Wextra -Wno-unused-parameter -Wno-misleading-indentation -std=c11 -O2 -Iinclude
LDFLAGS = -lm
SRC = $(wildcard src/*.c)
OBJ = $(SRC:.c=.o)
TARGET = libsto.a
TEST_SRC = tests/test_sto.c
TEST_EXE = tests/test_sto.exe
DEMO_SRC = demos/sto_demo_activation.c
DEMO_EXE = demos/sto_demo_activation.exe
BENCH_SRC = benches/sto_bench_pfdavg.c
BENCH_EXE = benches/sto_bench_pfdavg.exe

.PHONY: all test clean examples demo bench

all: $(TARGET)

$(TARGET): $(OBJ)
	ar rcs $@ $^

src/%.o: src/%.c include/*.h
	$(CC) $(CFLAGS) -c -o $@ $<

$(TEST_EXE): $(TEST_SRC) $(OBJ)
	$(CC) $(CFLAGS) -o $@ $< $(OBJ) $(LDFLAGS)

test: $(TEST_EXE)
	./$(TEST_EXE)

$(DEMO_EXE): $(DEMO_SRC) $(OBJ)
	$(CC) $(CFLAGS) -o $@ $< $(OBJ) $(LDFLAGS)

demo: $(DEMO_EXE)
	./$(DEMO_EXE)

$(BENCH_EXE): $(BENCH_SRC) $(OBJ)
	$(CC) $(CFLAGS) -o $@ $< $(OBJ) $(LDFLAGS)

bench: $(BENCH_EXE)
	./$(BENCH_EXE)

clean:
	rm -f src/*.o $(TARGET) tests/*.exe examples/*.exe demos/*.exe benches/*.exe
