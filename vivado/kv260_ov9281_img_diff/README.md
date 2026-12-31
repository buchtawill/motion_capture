# kv260_ov9281_img_diff

KV260 + OV9281 design with the `img_diff` IP (frame subtraction, `out = max(cur - prev, 0)`)
in the video datapath. Derived from `../kv260_ov9281`; the Zynq PS, CSI-2, VDMA, IIC and
interconnect configuration are unchanged, so one PetaLinux image serves both bitstreams.
Vivado 2024.1, part xck26-sfvc784-2LV-c.

## Datapath
```
OV9281 -> MIPI D-PHY -> CSI-2 RX subsystem (video_out)
       -> isp_math_wrapper_0 (s_axis -> m_axis, 200 MHz; statistics snoop)
       -> img_diff_wrapper_0 (s_axis -> m_axis, 200 MHz)
       -> AXI VDMA S2MM -> DDR
```
`../ip_repo/isp` sits AHEAD of img_diff so auto-exposure meters RAW frames even in diff
mode. Its stream path is wires only (tdata/tuser/tlast/tvalid forward, tready back), so it
cannot drop or alter video. Its histogram has its own 16-beat FIFO: if beats arrive faster
than it drains (e.g. a burst after img_diff backpressure) only the histogram bins
undercount (STATUS.HIST_FIFO_ERR); PIXEL_SUM and the video are unaffected.

The frame store is 28 UltraRAM288 (`DEPTH_WORDS` = 114688). See `../ip_repo/img_diff/README.md`.

## Address map
| Block | Base | Range |
|---|---|---|
| img_diff_wrapper_0 s_axi | 0xA0011000 | 0x1000 |
| isp_math_wrapper_0 s_axi | 0xA0012000 | 0x1000 |
All other addresses are unchanged from kv260_ov9281.

## Interrupts (xlconcat_0, NUM_PORTS=4 -> pl_ps_irq0)
In0 = VDMA s2mm_introut, In1 = CSI-2 csirxss_csi_irq, In2 = IIC iic2intc_irpt,
In3 = ISP frame_done_irq_o (latched level, LEVEL_HIGH, GIC SPI 92; the same line the
mocap design uses). img_diff has no IRQ.

## Build
- `make full` : clean + proj + bitstream + bit-bin (`proj` first generates the img_diff and ISP regblocks via PeakRDL)
- `make proj`, `make bitstream`, `make bit-bin`, `make gui`, `make clean`
- Logs: `logs/<target>.log`. Vivado runs via `tools/vivado_limited.sh` (memory cap).

## Outputs (in `kv260_ov9281_img_diff_proj/`)
`kv260_ov9281_img_diff_proj.bit`, `.xsa` (with bitstream), `.bit.bin` (for `fpgautil -b`).
