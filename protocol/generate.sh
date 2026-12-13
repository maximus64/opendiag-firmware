#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
set -eu
cd "$(dirname "$0")/.."
PYTHON=${PYTHON:-.venv/bin/python}
"$PYTHON" -m nanopb.generator.nanopb_generator -I protocol -D main/frontend/j2534 protocol/j2534.proto
protoc -I protocol --python_out=protocol protocol/j2534.proto
