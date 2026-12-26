#!/bin/sh
set -eu
bin="$1"
work="$(mktemp -d)"
cd "$work"

"$bin" --help > help.out
grep -q "Usage: kestrel-sim" help.out

if "$bin" nope > bad.out 2> bad.err; then
  echo "invalid duration succeeded" >&2
  exit 1
fi
grep -q "duration must be a finite number greater than zero" bad.err

if "$bin" -3 > neg.out 2> neg.err; then
  echo "negative duration succeeded" >&2
  exit 1
fi
grep -q "duration must be a finite number greater than zero" neg.err

"$bin" --steps 10 > steps.out
grep -q "Executing 10 physics and control loop ticks" steps.out

if "$bin" --steps nope > steps-bad.out 2> steps-bad.err; then
  echo "invalid --steps succeeded" >&2
  exit 1
fi
grep -q -- "--steps requires a positive integer" steps-bad.err

echo "kestrel-sim CLI checks passed"
