#!/bin/sh
set -eu
bin="$1"
"$bin" --help > help.out
grep -q "Usage: kestrel-vm" help.out
"$bin" -h > h.out
grep -q "Usage: kestrel-vm" h.out
if "$bin" Content/Blueprints extra > extra.out 2> extra.err; then
  echo "extra argument succeeded" >&2
  exit 1
fi
grep -q "unexpected extra argument" extra.err
echo "kestrel-vm CLI checks passed"
