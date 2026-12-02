#!/bin/sh
# Host test of common/Src/can_channels.c with ASan + UBSan. Usage: common/test/run.sh
set -e
here=$(cd "$(dirname "$0")" && pwd)
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
cc -std=c11 -g -O1 -Wall -Wextra -fsanitize=address,undefined -fno-sanitize-recover=undefined,float-cast-overflow \
   -fsanitize=float-cast-overflow -I"$here/../Inc" -o "$out/t" "$here/test_can_channels.c" -lm
"$out/t"
