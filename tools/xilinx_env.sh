# shellcheck shell=bash
# Single source of truth for Xilinx tool install paths. SOURCE it (bash), don't run it:
#
#   source tools/xilinx_env.sh                       # Vivado only (default)
#   source tools/xilinx_env.sh vivado vitis petalinux
#
# Scripts and Makefiles source this themselves, so nothing needs to be set up
# beforehand. Idempotent: a tool whose environment is already loaded is skipped.
#
# PER-MACHINE: the install root and version below are defaults for this machine.
# Override with env vars instead of editing, e.g.
#   XILINX_ROOT=/opt/Xilinx XILINX_VERSION=2024.2 make bitstream

XILINX_ROOT="${XILINX_ROOT:-/tools/Xilinx}"
XILINX_VERSION="${XILINX_VERSION:-2024.1}"
export XILINX_ROOT XILINX_VERSION

_xenv_source() { # <settings file>: source it with no positional args leaking in
    local f="$1"
    if [ ! -f "$f" ]; then
        echo "xilinx_env: $f not found (set XILINX_ROOT / XILINX_VERSION)" >&2
        return 1
    fi
    set --
    # Xilinx settings scripts aren't `set -u` clean
    local had_u=0; case $- in *u*) had_u=1; set +u ;; esac
    # shellcheck disable=SC1090
    . "$f" >/dev/null
    local rc=$?
    [ "$had_u" = 1 ] && set -u
    return $rc
}

_xenv_load() {
    local tool
    for tool in "${@:-vivado}"; do
        case "$tool" in
            vivado)    [ -n "${XILINX_VIVADO:-}" ] || _xenv_source "$XILINX_ROOT/Vivado/$XILINX_VERSION/settings64.sh"    || return 1 ;;
            vitis)     [ -n "${XILINX_VITIS:-}" ]  || _xenv_source "$XILINX_ROOT/Vitis/$XILINX_VERSION/settings64.sh"     || return 1 ;;
            petalinux) [ -n "${PETALINUX:-}" ]     || _xenv_source "$XILINX_ROOT/PetaLinux/$XILINX_VERSION/settings.sh"   || return 1 ;;
            *) echo "xilinx_env: unknown tool '$tool' (vivado|vitis|petalinux)" >&2; return 1 ;;
        esac
    done
}

_xenv_load "$@"
_xenv_rc=$?
unset -f _xenv_source _xenv_load
return $_xenv_rc 2>/dev/null || exit $_xenv_rc
