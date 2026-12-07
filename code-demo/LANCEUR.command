#!/bin/bash
# LANCEUR.command - double-clic : ouvre le lanceur des experiences LUNATIK
cd "$(dirname "$0")" || exit 1
if [ -x "../.venv/bin/python3" ]; then
    PY="../.venv/bin/python3"
else
    PY="python3"
fi
"$PY" lanceur.py
