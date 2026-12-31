#!/bin/bash
# gen_pl_dtsi.sh <xsa> <out.dtsi>
# Run the PetaLinux device-tree generator (xsct + device-tree-xlnx @ xlnx_rel_v2024.1,
# from the PetaLinux download mirror -- no network) on one XSA and keep only pl.dtsi.
# Scratch lives under build/dtsi_gen (gitignored).
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
plnx=$(dirname "$here")
source "$here/../../../tools/xilinx_env.sh" vitis

xsa=$(realpath "$1"); out=$(realpath -m "$2")
tag=xlnx_rel_v2024.1
mirror=$plnx/build/downloads/git2_github.com.Xilinx.device-tree-xlnx.git.tar.gz
work=$plnx/build/dtsi_gen
repo=$work/device-tree-xlnx

mkdir -p "$work"
if [ ! -d "$repo/.git" ]; then
    [ -f "$mirror" ] || { echo "missing $mirror (run petalinux-build once to fetch it)"; exit 1; }
    rm -rf "$work/mirror.git" && mkdir "$work/mirror.git"
    tar xzf "$mirror" -C "$work/mirror.git"
    git clone -q --branch "$tag" "$work/mirror.git" "$repo"
fi

run=$work/run_$(basename "$out" .dtsi)
rm -rf "$run"
(cd "$work" && xsct "$here/gen_pl_dtsi.tcl" "$xsa" "$repo" "$run" > "$run.log" 2>&1) \
    || { tail -30 "$run.log"; exit 1; }
[ -f "$run/pl.dtsi" ] || { tail -30 "$run.log"; echo "no pl.dtsi generated"; exit 1; }
cp "$run/pl.dtsi" "$out"
echo "generated $out"
