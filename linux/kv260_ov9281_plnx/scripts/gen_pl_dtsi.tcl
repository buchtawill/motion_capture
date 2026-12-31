# Generate the PL device-tree fragment (pl.dtsi) from an XSA, with the same
# generator (device-tree-xlnx) and OS options PetaLinux uses for this project
# (see components/plnx_workspace/device-tree/device-tree/device-tree.mss).
#
# usage: xsct gen_pl_dtsi.tcl <xsa> <device-tree-xlnx repo> <out dir>
# Only <out dir>/pl.dtsi is meaningful; the caller discards the rest.
lassign $argv xsa repo outdir

file mkdir $outdir
file copy -force $xsa $outdir/hardware_description.xsa
hsi open_hw_design $outdir/hardware_description.xsa
hsi set_repo_path $repo
hsi create_sw_design device-tree -os device_tree -proc psu_cortexa53_0

set os [hsi get_os]
hsi set_property CONFIG.console_device       psu_uart_1 $os
hsi set_property CONFIG.dt_overlay           true       $os
hsi set_property CONFIG.dt_setbaud           115200     $os
hsi set_property CONFIG.main_memory          PSU_DDR_0  $os
hsi set_property CONFIG.no_alias             true       $os
hsi set_property CONFIG.periph_type_overrides {{BOARD zynqmp-smk-k26-reva}} $os

hsi generate_target -dir $outdir
hsi close_hw_design [hsi current_hw_design]
exit
