import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

W, H = 100, 64
fig = plt.figure(figsize=(16, 10.24), dpi=200)
ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, W); ax.set_ylim(0, H); ax.axis('off')
NAVY = '#12306b'

def box(x, y, w, h, text, fc, ec, fs=10.5, bold=False, dashed=False, tc=NAVY, r=0.8, lw=1.6):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle=f'round,pad=0,rounding_size={r}', fc=fc, ec=ec, lw=lw, ls='--' if dashed else '-'))
    if text:
        ax.text(x + w / 2, y + h / 2, text, ha='center', va='center', fontsize=fs, color=tc, fontweight='bold' if bold else 'normal', linespacing=1.3)

def arrow(x1, y1, x2, y2, lw=2.2, color=NAVY):
    ax.add_patch(FancyArrowPatch((x1, y1), (x2, y2), arrowstyle='-|>', mutation_scale=18, lw=lw, color=color, shrinkA=0, shrinkB=0, zorder=6))

def line(pts, lw=2.2, color=NAVY):
    for (a, b), (c, d) in zip(pts[:-2], pts[1:-1]):
        ax.plot([a, c], [b, d], lw=lw, color=color, solid_capstyle='round', zorder=6)
    (a, b), (c, d) = pts[-2], pts[-1]
    arrow(a, b, c, d, lw=lw, color=color)

def label(x, y, text, fs=9.5, color=NAVY, style='normal', bold=False, ha='center'):
    ax.text(x, y, text, ha=ha, va='center', fontsize=fs, color=color, style=style, fontweight='bold' if bold else 'normal', linespacing=1.25)

# ---------------------------------------------------------------- title
label(50, 61.2, 'Hand-gesture recognition on a Zynq: one pipeline, two networks', fs=25, bold=True)
label(50, 58.2, 'PYNQ-Z2 (Zynq-7020), 100 MHz logic clock, IMU read through the FPGA, CNN or SNN in one reconfigurable partition', fs=12.5, color='#34508a')

Y0, HC = 29.5, 26.0      # the three big containers share one row

# ---------------------------------------------------------------- IMU
box(1.0, 38.0, 7.0, 10.0, 'IMU\nLSM6DSO32\n6 channels\n~101 Hz', '#e9edf5', '#5c6f95', fs=10, bold=True)
arrow(8.0, 43.0, 14.0, 43.0); label(10.2, 44.7, 'SPI', fs=11)

# ---------------------------------------------------------------- static PL
box(12.5, Y0, 24.0, HC, '', '#e8f3fb', '#2b88c8', dashed=True, r=1.2)
label(24.5, 53.7, 'PL (static)', fs=14, color='#17639a', bold=True)
box(14.0, 38.0, 9.4, 10.0, 'SPI controller\n+ BRAM writer\n(hardware\ntime stamp)', '#d6e9f8', '#4a97d1', fs=9.8)
box(24.9, 38.0, 10.5, 10.0, 'BRAM\nring buffer\n256 samples', '#d6e9f8', '#4a97d1', fs=9.8)
arrow(23.4, 43.0, 24.9, 43.0)
label(24.5, 33.4, 'AXI BRAM controller\nto the PS (GP0)', fs=9.5, color='#17639a')
arrow(35.4, 43.0, 43.0, 43.0)

# ---------------------------------------------------------------- PS
box(41.0, Y0, 28.0, HC, '', '#fff9e6', '#d9a520', dashed=True, r=1.2)
label(55.0, 53.7, 'PS (ARM Cortex-A9, bare metal)', fs=14, color='#9a6d00', bold=True)
box(43.0, 41.0, 11.2, 8.6, 'FIR or IIR filter\nQ15 fixed point,\nboth run on\nevery sample', '#d8f0dc', '#46a75b', fs=9.8)
box(56.2, 41.0, 11.4, 8.6, 'Trigger, trim,\nnormalise, 64 steps,\nwindow 64 x 6 Q8.8,\nstart IP, read class', '#e3ecfb', '#5a82cc', fs=9.4)
arrow(54.2, 45.3, 56.2, 45.3)
box(43.0, 31.0, 11.2, 6.8, 'UART output\n# PRED model, class,\nseq, time stamp', '#e9edf5', '#5c6f95', fs=9.4)
box(56.2, 31.0, 11.4, 6.8, 'Swap control\nGPIO bits and\nPCAP loader', '#f2e8fa', '#8a5cc2', fs=9.6)
line([(61.9, 41.0), (61.9, 39.4), (48.6, 39.4), (48.6, 37.8)])           # result to the UART box

# ---------------------------------------------------------------- reconfigurable partition
box(77.0, 36.0, 22.0, 19.5, '', '#f3ecfa', '#8a5cc2', dashed=True, r=1.2)
label(88.0, 53.7, 'PL: reconfigurable partition', fs=13.5, color='#6a3f9e', bold=True)
label(88.0, 51.6, 'one model at a time, partial bitstream 2.8 MB', fs=9.6, color='#6a3f9e', style='italic')
box(78.4, 45.4, 19.2, 4.6, 'CNN accelerator (HLS)', '#c9efe9', '#2fa595', fs=11, bold=True)
label(88.0, 44.4, 'or', fs=10, color='#6a3f9e', style='italic')
box(78.4, 37.6, 19.2, 5.6, 'SNN: spike encoder +\naccelerator (HLS)', '#fde3cc', '#e08a3c', fs=10.6, bold=True)
box(77.0, 29.5, 22.0, 5.2, 'PL (static): DFX control\ndecoupler, DDR shutdown, reset', '#d6e9f8', '#2b88c8', fs=9.6, dashed=False)

ax.add_patch(FancyArrowPatch((88.0, 34.7), (88.0, 36.0), arrowstyle='<|-|>', mutation_scale=12, lw=1.8, color='#2b88c8', shrinkA=0, shrinkB=0, zorder=6))
# window to the partition and result back
arrow(67.6, 47.4, 77.0, 47.4); label(73.0, 50.3, 'window\nin DDR\n(AXI HP0)', fs=9)
arrow(77.0, 41.6, 67.6, 41.6); label(73.0, 39.4, 'class,\nlogits\n(AXI-Lite)', fs=9)
# swap control to the DFX control block
line([(61.9, 31.0), (61.9, 27.4), (88.0, 27.4), (88.0, 29.5)], color='#8a5cc2')
label(75.0, 25.5, 'swap: decouple the control bus, shut down the DDR bus,\nhold reset, load the partial bitstream, release', fs=9.2, color='#6a3f9e')

# ---------------------------------------------------------------- bottom row
by, bh = 3.0, 17.0
line([(48.6, 31.0), (48.6, 23.4), (15.6, 23.4), (15.6, by + bh)])          # UART to the PC
label(32.0, 24.5, 'UART, 115200 baud', fs=9.6)

box(1.0, by, 29.2, bh, '', '#eaf4fc', '#2b88c8', lw=1.8)
label(15.6, by + bh - 2.0, 'PC: Python notebooks', fs=14.5, color='#17639a', bold=True)
label(15.6, by + bh - 4.4, '(read the serial port)', fs=10.2, color='#34508a')
label(15.6, by + 6.2, 'Record labelled takes (Record, Stop, Redo)\nLive demo: draw, read the prediction, swap\nTraining, validation and export of CNN and SNN', fs=10.0)
arrow(30.2, by + 8.5, 33.6, by + 8.5)

box(33.6, by, 31.8, bh, '', '#e6f6ec', '#46a75b', lw=1.8)
label(49.5, by + bh - 2.0, 'Runtime evaluation', fs=14.5, color='#2c7a3f', bold=True)
label(49.5, by + bh - 4.4, '(on the board, from the UART output)', fs=10.2, color='#2c7a3f')
label(49.5, by + bh - 6.4, 'identical held-out recordings', fs=9.6, color='#2c7a3f', style='italic')
box(35.0, by + 1.5, 14.4, 7.2, 'Accuracy\nsix configurations:\nCNN, SNN x raw, FIR, IIR', '#ffffff', '#9fcfae', fs=9.6, bold=True)
box(50.6, by + 1.5, 14.0, 7.2, 'Time and swap\nfilter, transfer, inference,\nswap downtime', '#ffffff', '#9fcfae', fs=9.6, bold=True)

box(68.6, by, 30.4, bh, '', '#f3ecfa', '#8a5cc2', lw=1.8)
label(83.8, by + bh - 2.0, 'Tool reports', fs=14.5, color='#6a3f9e', bold=True)
label(83.8, by + bh - 4.4, '(Vitis HLS and Vivado: synthesis, implementation, power)', fs=9.6, color='#6a3f9e')
label(83.8, by + bh - 6.4, 'static part identical in both configurations (pr_verify)', fs=9.6, color='#6a3f9e', style='italic')
box(70.0, by + 1.5, 13.6, 7.2, 'Resources\nLUT, FF, DSP, BRAM\nper module', '#ffffff', '#c3a8e0', fs=9.6, bold=True)
box(84.4, by + 1.5, 13.6, 7.2, 'Timing, power\nslack at 100 MHz,\npower estimate', '#ffffff', '#c3a8e0', fs=9.6, bold=True)

fig.savefig('system_overview.png', facecolor='white')
fig.savefig('system_overview.svg', facecolor='white')
print('saved')
