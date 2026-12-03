#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
if [ ! -x .venv/bin/python ]; then
    if python3 -c 'import flask, numpy, scipy, matplotlib' 2>/dev/null; then
        exec python3 app.py "$@"
    fi
    python3 -m venv .venv
fi
if ! .venv/bin/python -c 'import flask, numpy, scipy, matplotlib' 2>/dev/null; then
    .venv/bin/python -m pip install -r requirements.txt
fi
exec .venv/bin/python app.py "$@"
