#!/usr/bin/env bash
set -euo pipefail
if [[ $# -ne 1 ]]; then echo "usage: $0 <recovery-report.json>" >&2; exit 2; fi
python3 "$(dirname "$0")/recovery_gate.py" "$1"
