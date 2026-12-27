# ooc_synth.tcl -- out-of-context synthesis of mocap_wrapper (non-project mode).
#   vivado -mode batch -source ooc_synth.tcl -tclargs <MAX_BLOBS> <MAX_RUNS_PER_ROW> <mocap ip dir>
# Writes util.rpt, util_hier.rpt, timing.rpt into the current directory.

lassign $argv max_blobs max_runs ip
set part xck26-sfvc784-2LV-c
set_part $part

read_verilog -sv [list \
    $ip/rdl/rdl_out/rtl/mocap_regs_pkg.sv \
    $ip/rdl/rdl_out/rtl/mocap_regs.sv \
    $ip/../common/stream_fifo.sv \
    $ip/../isp/isp_histogram.sv \
    $ip/../blob_detect_rle/hdl/run_extractor.sv \
    $ip/../blob_detect_rle/hdl/row_merger.sv \
    $ip/../blob_detect_rle/hdl/blob_table.sv \
    $ip/../gfi/hdl/gfi.sv \
    $ip/hdl/mocap_top.sv]
read_verilog $ip/hdl/mocap_wrapper.v

synth_design -top mocap_wrapper -part $part -mode out_of_context \
    -include_dirs [list $ip/rdl] \
    -generic MAX_BLOBS=$max_blobs -generic MAX_RUNS_PER_ROW=$max_runs

# 200 MHz, same as the kv260 build
create_clock -period 5.000 -name aclk [get_ports aclk]

report_utilization -file util.rpt
report_utilization -hierarchical -hierarchical_depth 4 -file util_hier.rpt
report_timing_summary -file timing.rpt
puts "ooc_synth: MAX_BLOBS=$max_blobs MAX_RUNS_PER_ROW=$max_runs done"
