#!/bin/bash
# Interactive convenience: `source boot_env.sh` loads every Xilinx tool + the Python venv.
# Tool paths live in tools/xilinx_env.sh only -- Makefiles/scripts source that themselves.
_repo="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

source "$_repo/tools/xilinx_env.sh" vivado vitis petalinux

source "$_repo/.venv/bin/activate"
unset _repo
