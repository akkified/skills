#!/bin/sh
# Run from any directory. The VEX makefile only builds src/.
set -eu
cd "$(dirname "$0")/.."
out=$(mktemp -d "${TMPDIR:-/tmp}/cascade-test.XXXXXX")
trap 'rm -rf "$out"' EXIT
# One autonomous for every field: run it on the 144 in practice field, on a
# 140.41 in VEX field, then the loader-only practice start.
for name in wall_test localization_test driver_toggle_test brain_map_test skills_sim full_skills_sim loader_sim selector_sim; do
  source_name=$name
  set --
  if [ "$name" = selector_sim ]; then
    source_name=skills_sim
    set -- -DTEST_SELECTOR=1
  elif [ "$name" = loader_sim ]; then
    source_name=skills_sim
    set -- -DRUN_LOADER_ONLY=1
  elif [ "$name" = full_skills_sim ]; then
    source_name=skills_sim
    set -- -DRUN_FULL_SKILLS=1
  fi
  # The simulator's range sensors have no delay, so no delay compensation.
  "${CXX:-c++}" -std=c++11 -O1 -Wall -Wextra -Werror -DSENSOR_LATENCY=0 -Itests/host -Iinclude \
    "$@" "tests/$source_name.cpp" -o "$out/$name"
  if [ "$source_name" = skills_sim ] && [ "${TRACE:-0}" != 1 ]; then
    "$out/$name" > "$out/pose.log" || { tail -n 30 "$out/pose.log"; exit 1; }
  else
    "$out/$name"
  fi
done
