CC = gcc
CFLAGS = -Wall -Wextra -O3
LDFLAGS_SOL = -lpthread -lncurses -lm
LDFLAGS_HELP = -lpthread

TARGETS = solution helper

.PHONY: all build clean test run help

all: build

build: $(TARGETS)

solution: solution.c helper.h
	$(CC) $(CFLAGS) solution.c $(LDFLAGS_SOL) -o solution

helper: helper.c helper.h
	$(CC) $(CFLAGS) helper.c $(LDFLAGS_HELP) -o helper

test: build
	python3 testcase_gen.py
	./helper 1

clean:
	rm -f $(TARGETS) *.out *.o testcase*.txt

help:
	@echo "Available Makefile Targets:"
	@echo "  make build    - Compile solution and helper executables"
	@echo "  make test     - Generate testcase1.txt and execute simulation"
	@echo "  make clean    - Remove built binaries and generated testcases"
