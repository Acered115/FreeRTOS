#!/usr/bin/env bash
set -euo pipefail

if [[ "${1:-}" == "1" ]]; then
    CLEAN_COMMAND='make clean'
    echo "arg1 is 1"
else
    CLEAN_COMMAND="echo 'not cleaning'"
    echo "arg1 is not 1"
fi

$CLEAN_COMMAND
make USER_DEMO=RW_DEMO
./build/posix_demo 