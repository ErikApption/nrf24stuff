#!/usr/bin/env bash
SCRIPT_DIR=$( cd -- "$( dirname -- "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )
set -e
# pyproject.toml lives in the repository root, one level up
cd "${SCRIPT_DIR}/.."
exec poetry run python -u "${SCRIPT_DIR}/rpi_bedroom.py" "$@"
