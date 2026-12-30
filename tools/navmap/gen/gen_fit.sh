#!/bin/sh
# run the generator until every block fits (it lowers per-block budgets in <out>/factors.json)
out=$2
# fixed string hashing: set and dict orders, and with them link numbers in the output, repeat from run to run
export PYTHONHASHSEED=0
for i in 1 2 3 4 5 6 7 8; do
  "${PYTHON:-python3}" "$(dirname "$0")/gen_region.py" "$@" > "$out.log" 2>&1; rc=$?
  grep -v Warning "$out.log" | grep "too big\|failed\|WARNING\|own links\|external links" | tail -8
  [ $rc -eq 0 ] && { echo "done after $i runs"; exit 0; }
  [ $rc -ne 3 ] && { tail -5 "$out.log"; exit $rc; }
done
exit 1
