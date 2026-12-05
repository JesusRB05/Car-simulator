#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 The Car Simulator contributors
#
# Runs `cmake` (configure or build) and, if it fails, repeats the errors of the
# output as an error annotation, readable on the run page without opening logs.
set -uo pipefail

log="$(mktemp)"
tool=cmake
if [ "${1:-}" = "ctest" ]; then
    tool=ctest
    shift
fi
"$tool" "$@" 2>&1 | tee "$log"
status=${PIPESTATUS[0]}
if [ "$status" -ne 0 ]; then
    pattern='^(CMake Error|error:)|error: |VUID'
    if [ "$tool" = "ctest" ]; then
        pattern='\[vulkan\] \[(warning|error)|VUID|validation message|VK_ERROR'
    fi
    message="$( (grep -a -E -A2 "$pattern" "$log" | head -n 60; echo '--- tail ---'; tail -n 15 "$log") |
        sed -e 's/%/%25/g' -e 's/\r//g' | awk '{ printf "%s%%0A", $0 }')"
    echo "::error title=${tool} step failed::${message}"
fi
exit "$status"
