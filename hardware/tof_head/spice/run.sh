#!/usr/bin/env bash
# Run the ToF-head SPICE checks with ngspice in the spice-ai container. Each sim has a hard time limit.
set -u
cd "$(dirname "$0")"
LIMIT=${LIMIT:-120}
tar c *.cir | timeout $((LIMIT * 4)) docker run -i --rm --name "tofhead-spice-$$" --stop-timeout 5 spice-ai-bakeoff:1 sh -c "
  cd \$(mktemp -d) && tar x
  for f in ${*:-i2c_rise ldo_load head_motor}; do
    echo \"== \$f\"; start=\$(date +%s)
    timeout $LIMIT ngspice -b \$f.cir > \$f.log 2>&1; rc=\$?
    [ \$rc = 124 ] && echo \"TIMEOUT after ${LIMIT}s\"
    grep -E 'RESULT|abort|too small|failed' \$f.log
    echo \"(\$((\$(date +%s) - start)) s)\"
  done"
