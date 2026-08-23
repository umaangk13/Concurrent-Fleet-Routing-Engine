#!/bin/bash

# Run testcase generator
#python3 testcase_gen.py

# Compile solutions
gcc solution.c -lpthread -o solution -lpthread -lncurses -lm
gcc helper.c -lpthread -o helper

# Run helper with argument passed to script
./helper "$1"