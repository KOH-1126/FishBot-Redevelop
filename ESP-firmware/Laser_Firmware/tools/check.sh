#!/usr/bin/env bash
set -e
TASK_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
TEST_BINARY="$(mktemp /tmp/m1c1-core-XXXXXX)"
trap 'rm -f "$TEST_BINARY"' EXIT
g++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
    -I "$TASK_DIR/include" "$TASK_DIR/test/native/core_test.cpp" -o "$TEST_BINARY"
"$TEST_BINARY" /tmp/lidar-wire-fixture.bin
/usr/bin/python3 -m unittest discover -s "$TASK_DIR/test/native" -p 'test_*.py' -v
source /opt/ros/humble/setup.bash
/usr/bin/python3 "$TASK_DIR/test/native/ros_integration.py"
