#!/usr/bin/env bash
set -euo pipefail
if [[ $# -ne 1 ]]; then echo "usage: $0 <performance-report.json>" >&2; exit 2; fi
python3 "$(dirname "$0")/performance_gate.py" "$1"
