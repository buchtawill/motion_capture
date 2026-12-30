from lib import *
# KV260 + OV9281 datapath (vivado/kv260_ov9281/src/bd/system.tcl) and a deep dive on
# mocap_wrapper_0 (vivado/ip_repo/mocap/hdl/mocap_top.sv). Facts as of commit 45e66c0.
d = Dia('01_kv260_ov9281_datapath', 2340, 2020)
PA = d.PA
d.text('t', 20, 6, 1800, 28, H('KV260 + OV9281 capture datapath'), fs=16)
d.text('leg', 20, 34, 1800, 20, H('', 'blue PL, green video, purple memory, yellow PS / SW, teal clock / IRQ, grey debug, white pins'), fs=11)

# ============================ A. system datapath ============================
# external (left)
d.box('mux', 40, 100, 180, 70, H('I2C mux', 'sensor @ 0x60'), 'white', fs=10)
d.box('ov', 40, 330, 180, 120, H('OV9281', 'mono, 1280x800'), 'white', fs=10)

# PL
d.box('pl', 250, 70, 1260, 710, H('PL @ 200 MHz'), 'blue', cont=True)
d.box('iic', 290, 100, 220, 70, H('axi_iic_0', '0xA002_0000'), 'blue', fs=10)
d.box('periph', 890, 100, 260, 170, H('AXI interconnect', 'HPM0 / HPM1 in'), 'blue', fs=10)
d.box('csi', 290, 330, 220, 120, H('MIPI CSI-2 RX', '2 lanes, RAW8', '0xA001_0000'), 'blue', fs=10)
d.box('moc', 580, 330, 240, 120, H('mocap_wrapper_0', 'histogram + blobs', '0xA001_1000'), 'blue', fs=10, stroke='#b85450')
d.box('vdma', 890, 330, 220, 120, H('axi_vdma_0', 'S2MM to DDR', '0xA000_0000'), 'green', fs=10)
d.box('smc', 1180, 330, 150, 120, H('SmartConnect'), 'blue', fs=10)
d.box('concat', 290, 540, 860, 80, H('xlconcat_0 -> pl_ps_irq0', 'In3 = mocap frame_done (level)'), 'teal', fs=10)
d.box('clk', 290, 660, 400, 90, H('clk_wiz_0', '100 -> 200 MHz'), 'teal', fs=10)
d.box('ila', 750, 660, 400, 90, H('system_ila_0', 'debug'), 'grey', fs=10)
d.text('note', 1190, 650, 310, 110, H('', 'Video is never stalled: the blob path drops beats instead.'), fs=10)

# PS + Linux
d.box('psc', 1540, 70, 760, 740, H('PS + Linux'), 'yellow', cont=True)
d.box('ps', 1570, 110, 320, 300, H('Zynq MPSoC PS', '4x Cortex-A53'), 'yellow', fs=10)
d.box('ddr', 1650, 480, 240, 80, H('DDR4', 'frame buffers'), 'purple', fs=10)
d.box('dp', 1650, 630, 240, 110, H('DisplayPort', 'video + box overlay', '1920x1080'), 'green', fs=10)
d.box('kern', 1930, 110, 340, 250, H('Kernel drivers', 'V4L2 (/dev/video0)', 'UIO (mocap regs + IRQ)', 'DRM / KMS'), 'yellow', fs=10)
d.box('apps', 1930, 420, 340, 330, H('Apps', 'mocap-hdmi-drm:', 'zero-copy display', '+ blob boxes', 'mocap-server'), 'yellow', fs=10)
d.box('hdmi', 1650, 830, 240, 44, H('HDMI out'), 'white', fs=10)

# edges A
d.edge('mux', PA('mux', 'b', 130), 'ov', PA('ov', 't', 130), 'I2C')
d.edge('iic', PA('iic', 'l', 135), 'mux', PA('mux', 'r', 135), 'I2C')
d.edge('ov', PA('ov', 'r', 390), 'csi', PA('csi', 'l', 390), 'MIPI')
d.edge('csi', PA('csi', 'r', 390), 'moc', PA('moc', 'l', 390), 'AXIS', color='#82b366')
d.edge('moc', PA('moc', 'r', 390), 'vdma', PA('vdma', 'l', 390), 'AXIS', color='#82b366')
d.edge('vdma', PA('vdma', 'r', 390), 'smc', PA('smc', 'l', 390), 'S2MM', color='#9673a6')
d.edge('smc', PA('smc', 'r', 390), 'ps', PA('ps', 'l', 390), 'HP', color='#9673a6')
d.edge('ps', PA('ps', 'l', 180), 'periph', PA('periph', 'r', 180), 'HPM')
d.edge('periph', PA('periph', 'b', 1000), 'vdma', PA('vdma', 't', 1000), 'M00')
d.edge('periph', PA('periph', 'l', 200), 'csi', PA('csi', 't', 400), 'M01', via=[(400, 200)])
d.edge('periph', PA('periph', 'l', 230), 'moc', PA('moc', 't', 700), 'M03', via=[(700, 230)])
d.edge('periph', PA('periph', 'l', 135), 'iic', PA('iic', 'r', 135), 'M02')
d.edge('csi', PA('csi', 'b', 450), 'concat', PA('concat', 't', 450), 'In1', color='#2f8f9a')
d.edge('moc', PA('moc', 'b', 700), 'concat', PA('concat', 't', 700), 'In3', color='#2f8f9a')
d.edge('vdma', PA('vdma', 'b', 1000), 'concat', PA('concat', 't', 1000), 'In0', color='#2f8f9a')
d.edge('concat', PA('concat', 'r', 580), 'ps', PA('ps', 'b', 1600), 'IRQ', via=[(1600, 580)], color='#2f8f9a')
d.edge('ps', PA('ps', 'b', 1770), 'ddr', PA('ddr', 't', 1770), '', color='#9673a6', both=True)
d.edge('ddr', PA('ddr', 'b', 1770), 'dp', PA('dp', 't', 1770), 'scanout', color='#9673a6')
d.edge('dp', PA('dp', 'b', 1770), 'hdmi', PA('hdmi', 't', 1770), '', color='#82b366')
d.edge('kern', PA('kern', 'l', 230), 'ps', PA('ps', 'r', 230), '', both=True, color='#d6b656')
d.edge('apps', PA('apps', 't', 2100), 'kern', PA('kern', 'b', 2100), 'ioctl', both=True, color='#d6b656')
d.edge('apps', PA('apps', 'l', 690), 'dp', PA('dp', 'r', 690), '', color='#d6b656')

# ============================ B. mocap deep dive ============================
d.text('tb', 20, 925, 2000, 24, H('mocap_wrapper_0 deep dive (mocap_top.sv, 32 blobs / 32 runs per row)'), fs=14)
d.box('mc', 250, 980, 1810, 1000, H('mocap_top'), 'blue', cont=True)
# pins
d.box('p_sax', 40, 1040, 180, 70, H('s_axis', '4 px / beat'), 'white', fs=10)
d.box('p_max', 2090, 1040, 210, 70, H('m_axis', 'to VDMA'), 'white', fs=10)
d.box('p_axil', 40, 1820, 180, 60, H('s_axi', 'AXI4-Lite'), 'white', fs=10)
d.box('p_irq', 2090, 1820, 210, 60, H('frame_done_irq_o', 'level'), 'white', fs=10)
d.box('p_clk', 40, 1910, 180, 50, H('aclk 200 MHz'), 'white', fs=10)

# lane 1: video
d.box('acc', 290, 1030, 200, 90, H('accept', 'tready = out FIFO space'), 'blue', fs=10)
d.box('ofifo', 1700, 1030, 260, 90, H('u_out_fifo', 'depth 8'), 'green', fs=10)
# lane 2: histogram
d.box('hist', 560, 1170, 420, 120, H('2x isp_histogram + pixel sum', '256 bins, one per result bank'), 'blue', fs=10)
# lane 3: blob pipeline
d.box('ififo', 290, 1360, 200, 130, H('u_in_fifo', 'depth 64', 'drops when full'), 'blue', fs=10)
d.box('gfi', 550, 1360, 230, 130, H('gfi', 'optional 3x3 blur'), 'blue', fs=10)
d.box('rext', 840, 1360, 230, 130, H('run_extractor', 'threshold -> runs'), 'blue', fs=10)
d.box('rmrg', 1130, 1360, 250, 130, H('row_merger', '8-connected labels'), 'blue', fs=10)
d.box('btab', 1440, 1360, 270, 130, H('blob_table', 'union-find', 'count, sums, bbox'), 'blue', fs=10)
d.box('bbuf', 1770, 1360, 260, 130, H('blob results', '2 banks x 32'), 'purple', fs=10)
# lane 4: control
d.box('fc', 290, 1560, 560, 160, H('Frame-control FSM', 'SCRUB -> WAIT_SOF -> PROCESS ->', 'FINALIZE -> COPY -> PUBLISH'), 'blue', fs=10)
d.box('own', 920, 1560, 560, 160, H('Ownership FSM', 'publish: swap banks, IRQ high', 'ACK: release bank, IRQ low'), 'blue', fs=10)
# lane 5: registers
d.box('regs', 290, 1790, 1150, 150, H('mocap_regs (PeakRDL)', 'CTRL, CMD, STATUS, FRAME_ID, DROPPED_FRAMES', 'histogram + blob read windows'), 'blue', fs=10)
d.text('util', 1500, 1740, 440, 120, H('', 'OOC routed @ 200 MHz: 3.5k LUT, 2.6k FF, 2.5 BRAM, WNS +0.76 ns'), fs=10)

# edges B
d.edge('p_sax', PA('p_sax', 'r', 1075), 'acc', PA('acc', 'l', 1075), 'AXIS', color='#82b366')
d.edge('acc', PA('acc', 'r', 1075), 'ofifo', PA('ofifo', 'l', 1075), 'video', color='#82b366')
d.edge('ofifo', PA('ofifo', 'r', 1075), 'p_max', PA('p_max', 'l', 1075), 'AXIS', color='#82b366')
d.edge('acc', PA('acc', 'b', 460), 'hist', PA('hist', 'l', 1230), 'snoop', via=[(460, 1230)])
d.edge('acc', PA('acc', 'b', 340), 'ififo', PA('ififo', 't', 340), 'copy')
d.edge('ififo', PA('ififo', 'r', 1425), 'gfi', PA('gfi', 'l', 1425), 'px')
d.edge('gfi', PA('gfi', 'r', 1425), 'rext', PA('rext', 'l', 1425), 'px')
d.edge('rext', PA('rext', 'r', 1425), 'rmrg', PA('rmrg', 'l', 1425), 'runs')
d.edge('rmrg', PA('rmrg', 'r', 1425), 'btab', PA('btab', 'l', 1425), 'ids')
d.edge('btab', PA('btab', 'r', 1425), 'bbuf', PA('bbuf', 'l', 1425), 'copy', color='#9673a6')
d.edge('fc', PA('fc', 't', 660), 'gfi', PA('gfi', 'b', 660), 'control')
d.edge('btab', PA('btab', 'b', 1460), 'own', PA('own', 't', 1460), 'done')
d.edge('fc', PA('fc', 'r', 1640), 'own', PA('own', 'l', 1640), 'PUBLISH')
d.edge('own', PA('own', 'r', 1600), 'bbuf', PA('bbuf', 'b', 1900), 'bank', via=[(1900, 1600)], color='#9673a6')
d.edge('own', PA('own', 'r', 1690), 'p_irq', PA('p_irq', 'l', 1850), 'IRQ', via=[(1960, 1690), (1960, 1850)], color='#2f8f9a')
d.edge('regs', PA('regs', 't', 570), 'fc', PA('fc', 'b', 570), 'ctrl', both=True)
d.edge('regs', PA('regs', 't', 1200), 'own', PA('own', 'b', 1200), 'status', both=True)
d.edge('p_axil', PA('p_axil', 'r', 1850), 'regs', PA('regs', 'l', 1850), '')

save(d, '01_kv260_ov9281_datapath.drawio')
