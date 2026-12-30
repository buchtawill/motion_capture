#!/usr/bin/env bash
# Run Vivado inside a transient systemd user scope with a memory cap, so a runaway
# synth/impl gets throttled/killed instead of taking down the whole machine.
#   MemoryHigh = soft limit: kernel throttles + reclaims aggressively above it
#   MemoryMax  = hard limit: OOM-kill inside the scope above it
# These are PER-MACHINE values (tuned for a 32 GB host) -- override with env vars
# or edit the defaults below. See README "Memory limit for Vivado builds".
set -euo pipefail

# Load Vivado (paths live in xilinx_env.sh); no-op if already sourced.
source "$(dirname "${BASH_SOURCE[0]}")/xilinx_env.sh" vivado

MEM_HIGH="${VIVADO_MEM_HIGH:-26G}"
MEM_MAX="${VIVADO_MEM_MAX:-27G}"

if ! command -v systemd-run >/dev/null 2>&1 || ! systemctl --user show-environment >/dev/null 2>&1; then
    echo "vivado_limited: systemd user session unavailable -- running Vivado WITHOUT a memory limit" >&2
    exec vivado "$@"
fi

# MemorySwapMax=0 so the hard limit isn't dodged by pushing into swap.
exec systemd-run --user --scope --quiet --collect \
    -p MemoryHigh="$MEM_HIGH" -p MemoryMax="$MEM_MAX" -p MemorySwapMax=0 \
    vivado "$@"
