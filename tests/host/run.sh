#!/bin/sh
# Build and run the host test of the leggett_bed engine (needs g++ or clang++).
set -e
cd "$(dirname "$0")"
out="${TMPDIR:-/tmp}/leggett_bed_engine_test"
${CXX:-g++} -std=gnu++20 -Wall -Wextra -Wno-unused-parameter -DUSE_ESP32 -Istubs \
  engine_test.cpp ../../components/leggett_bed/leggett_bed.cpp -o "$out" -lpthread
"$out" "$@"
