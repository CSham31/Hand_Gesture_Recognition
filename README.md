# Hand-gesture recognition on a Zynq: CNN against SNN, FIR against IIR, and runtime model swapping with DFX

An embedded system that recognises hand-drawn gestures (circle, square, triangle, stroke, idle) from a hand-held IMU on a PYNQ-Z2 (Zynq-7020). The sensor is read through the FPGA, filtered with a fixed-point FIR or IIR filter, turned into a 64 x 6 window, and classified by a **CNN** or a **spiking neural network (SNN)** running in programmable logic. The prediction is sent over UART. The CNN and the SNN share one reconfigurable partition and can be exchanged at runtime with **Dynamic Function eXchange (DFX)**.

Made for the mini project "FPGA-Accelerated Hand-Gesture Recognition Using IMU Data: Comparing CNNs and SNNs" (SDU, 2026). Tools: Vivado, Vitis and Vitis HLS 2026.1, TensorFlow 2.22.

**Contents:** [1 System](#1-system) · [2 Status](#2-status-against-the-assignment) · [3 Results](#3-results-so-far) · [4 Layout](#4-repository-layout) · [5 Reproduce](#5-reproduce) · [6 Hardware notes](#6-hardware-notes) · [7 Data](#7-data-and-privacy) · [8 Open items](#8-open-items) · [9 Tools](#9-tools-and-ai-assistance)

---

## 1. System

```
 LSM6DSO32 IMU --SPI--> PL: SPI controller + BRAM writer --> BRAM ring buffer (256 samples, hardware time stamp)
                                                                   |
                                                                   v
                       PS (ARM, bare metal): reads the ring buffer
                          FIR and IIR filters (Q15 fixed point, both run on every sample)
                          gesture trigger (key g / s), trim, normalise, 64 steps, Q8.8 window in DDR
                                                                   |  AXI-Lite (control)   AXI HP0 (the IP reads the window from DDR)
                                                                   v
                       PL: reconfigurable partition rp_nn  =  CNN  or  SNN  (Vitis HLS IP, same ports)
                                                                   |
                                                                   v
                       PS: UART line   # PRED model=cnn stream=iir class=2 triangle seq=... ts=... logits_q88=...
```

* **Input:** three-axis acceleration and three-axis angular rate (six channels), +-4 g and +-250 deg/s, about 101 Hz. Time stamps come from a timer in the FPGA.
* **Classes:** circle, square, triangle, stroke, idle.
* **Window:** the gesture is trimmed to the part where the hand moves, normalised per recording (mean removed, accelerometer and gyro each divided by their RMS, nothing is fitted on data), resampled to 64 steps and rounded to Q8.8. The same steps are in Python (`scripts/preprocessing_features.ipynb`) and in C on the board.
* **Filters:** 31-tap Hamming FIR and 2nd-order Butterworth IIR, both 15 Hz low-pass, Q15 coefficients, causal, DC gain exactly 1. They run on the PS. The IP gets one set of weights per path (raw, FIR, IIR) and the register `filter_sel` picks it, so the deployment filter can be chosen late.
* **CNN:** 1D depthwise-separable CNN, 893 parameters while training and 773 after BatchNorm is folded into the convolutions, 37,696 multiply-accumulates per window.
* **SNN:** signed-delta encoder (threshold 18/256, one ON and one OFF neuron per channel, 12 inputs), fully connected 12-64-32-5 with leaky integrate-and-fire neurons (beta = 115/128, threshold 1, 64 time steps), trained with a surrogate gradient, class = largest summed output membrane. 3,077 parameters.
* **DFX:** the two accelerators are alternative modules of one partition. The control bus is isolated with a DFX Decoupler, the DDR bus with a DFX AXI Shutdown Manager, and the partition has its own reset bit. The PS loads the partial bitstream through the PCAP and checks the new model with six stored windows.

## 2. Status against the assignment

| Task of the assignment | State | Where |
|---|---|---|
| 1 Gestures and dataset | Done: 5 sessions, 4 people, 500 takes. Robustness runs (speed, orientation) are not done | [Data](#7-data-and-privacy), `scripts/preprocessing_features.ipynb`, `scripts/imu_recorder.ipynb` |
| 2 FIR and IIR design and comparison | Design, fixed-point arithmetic, frequency responses, delay, comparison with float and IIR stability are done. A noise-attenuation figure over a justified band is still to be added | `scripts/preprocessing_features.ipynb`, section 3 |
| 3 CNN | Done in software, integer model verified against the C++ | `scripts/cnn_training.ipynb` |
| 4 SNN | Done in software. The required trade-off study (encoding threshold or time steps against accuracy and cost) is **not done** | `scripts/snn_training.ipynb` |
| 5 FPGA acceleration | Both IPs synthesised and implemented, C++ checked against the Python integer model (300 cases each, 0 mismatches). Simulation of reset, framing and malformed samples is not done | `implementation/hls`, `reports/` |
| 6 Integration and live demo | Live demo works from the SD card. The separate timing measurements (acquisition, filter, transfer, inference, output) are still to be measured on the board | `scripts/board_app.ipynb`, `boot/` |
| 7 Fair comparison of six configurations | Validation results for all six are in [Results](#3-results-so-far). **The test set has not been run yet** (reserved for the end) | `results/` |
| Bonus: DFX swap CNN to SNN | Implemented and verified in Vivado (static part identical in both configurations). First on-board swap and its timing are still to be measured | `implementation/vivado_read_imu`, `reports/reports` |
| Report (5 pages), 15 minute video | Not part of this repository | |
| Electrical-engineering PCB task (XC7S6) | Not covered in this repository | |

## 3. Results so far

### Data and split
Five sessions of 100 takes each (20 per class). The split is by person and was fixed before any window was made.

| Session | Person | Split | Sample rate (time stamps) |
|---|---|---|---|
| `user1_s1` | user1 | train | 104 Hz (computed from the sequence number) |
| `chamath_s1` | chamath | train | 101.4 Hz (hardware timer) |
| `chamath_s2` | chamath | train | 104 Hz (computed) |
| `user2_s1` | user2 | validation | 104 Hz (computed) |
| `user3_s1` | user3 | test | 101.4 Hz (hardware timer) |

Windows: 3,300 for training (300 originals and 10 random variants of each, only training takes are augmented), 100 for validation, 100 for test. Of the 500 takes, 138 are longer than 5 s and are cut to 5 s as on the board. The test person's session is noticeably noisier than the others (rest noise on the accelerometer z axis about 100 counts against 7 to 30), which may lower the test accuracy.

### Filters (designed for 101.4 Hz)

| | FIR | IIR |
|---|---|---|
| Structure | 31 taps, Hamming, 15 Hz | 2nd-order Butterworth, 15 Hz |
| -3 dB point | 13.7 Hz | 15.0 Hz |
| Attenuation at 40 Hz | 59 dB | 31 dB |
| Delay | 15 samples (148 ms) at all frequencies | 15 ms at 5 Hz |
| Worst difference to the float filter (40 takes) | 0.6 counts | 1.0 counts |
| Stability after quantisation | not applicable | poles at radius 0.526 |

### Recognition, validation person (mean of 3 seeds, best seed in brackets)

| Input path | CNN | SNN |
|---|---|---|
| raw | 0.917 (0.96) | 0.813 (0.83) |
| FIR | 0.903 (0.91) | 0.797 (0.81) |
| IIR | 0.937 (0.94) | 0.787 (0.79) |

The validation set has 20 windows per class, so one window is five percentage points and the differences between the paths are small. The CNN on raw input has one weak seed (0.83), IIR is the steadiest (spread 0.006). Idle is recognised perfectly by both networks on validation (no false alarms, no gesture called idle). The CNN's weakest class on the FIR path is the square (14 of 20, six go to triangle), and the SNN mostly confuses square and triangle. Confusion matrices, learning curves and per-class precision and recall are in `results/`.

![CNN validation confusion](results/figures/cnn_validation_confusion.png)

### Integer models and C++
After quantisation (weights to 16 bit with one shift per layer for the CNN, weights times 512 for the SNN) the integer CNN gives the same class as the float CNN on 100 % of the validation windows, the integer SNN on 95 %, 97 % and 99 % (raw, FIR, IIR) because a spiking network reacts to rounding. The C++ kernels reproduce the Python integer models bit for bit on 300 cases each.

### Hardware (PYNQ-Z2, 100 MHz)

| | CNN | SNN |
|---|---|---|
| HLS estimate, latency | 2,925 cycles (29.25 us) | 20,841 cycles (208.4 us) |
| HLS estimate, LUT / FF / DSP / BRAM18 | 31,753 / 12,594 / 91 / 4 | 13,017 / 7,616 / 3 / 47 |
| After synthesis in Vivado, LUT / FF / DSP / BRAM tiles | 11,304 / 6,186 / 87 / 1.5 | 5,402 / 5,154 / 3 / 23 |
| Whole design with this module in the partition, worst setup slack (routed, 100 MHz) | +0.678 ns | +1.626 ns |

The HLS numbers are tool estimates, the Vivado numbers are after synthesis of each module. Hold slack of the whole design is +0.011 ns in both configurations. The partition has no critical DRC warning and `pr_verify` confirms that the static logic is identical in both configurations, so either partial bitstream can be loaded into the running design.

| DFX bitstreams | Size |
|---|---|
| Full bitstream | 4,045,770 bytes |
| Partial bitstream (either model) | 2,792,695 bytes (69 % of the full one) |

![Floorplan with the CNN](reports/figures/dfx_floorplan_cnn.png)
![Floorplan with the SNN](reports/figures/dfx_floorplan_snn.png)

The partition is one column of the chip, full height (25,200 LUT, 120 DSP and 60 BRAM tiles available). Its size is set by the larger module in each resource: the CNN needs the LUTs and the DSPs, the SNN needs the block RAM. Because of that the saving from sharing is mainly the SNN's 5.4k LUT. DSP and BRAM are almost not saved, since each is dominated by a different module. An earlier wide floorplan gave a partial bitstream larger than the full one, which is why the final partition is a narrow column.

Program size on the board: the live program has 57,401 bytes of code and 1,528 bytes of data (`reports/vitis/`). Tool power estimates and further Vivado reports are in `reports/reports/`.

## 4. Repository layout

```
data/sessions/            the recordings: <person>_s<N>/<label>_NNN.csv (t_us,ax,ay,az,gx,gy,gz in g and deg/s) and meta.csv
data/processed/           made by the preprocessing notebook (not in git)
scripts/
  preprocessing_features.ipynb   read, analyse, filter (raw / FIR / IIR), window, augment, split, save, spike encoding
  cnn_training.ipynb             CNN training, validation, integer export, C++ check
  snn_training.ipynb             SNN training, validation, integer export, C++ check
  imu_recorder.ipynb             IMU monitor and recorder (Record, Stop, Redo) for new data
  board_app.ipynb                live demo: draw a gesture, read the prediction, swap the model
  board_link.py                  serial link to the board (used by the two notebooks above)
  dfx_flow.tcl, run_dfx.tcl      Vivado DFX flow stages; helper to start the board over JTAG
models/                   trained models: cnn_<path>.keras, snn_<path>.weights.h5 (best seed per path)
results/                  validation tables and figures of both networks
implementation/
  hls/                    Vitis HLS sources: cnn, snn (kernel, weights header, test vectors, config), tb.cpp
  vivado_read_imu/        Vivado project sources: IMU path, block designs, DFX modules, constraints with the floorplan
  vitis_imu/              earlier program without DFX, and the two HLS components with their synthesis reports and IP zips
  vitis_dfx/              the DFX program (dfx_swap_test/src: dfx_live.c, dfx_core.h, dfx_replay.h, filters, window)
  sd_boot/                boot.bif and make_boot.bat to build BOOT.bin
boot/
  dfx/BOOT.bin            SD card image of the DFX design (CNN loaded, both partial bitstreams inside)
  cnn+snn/BOOT.bin        SD card image of the first design, both networks in the bitstream, no DFX
reports/
  reports/                DFX implementation reports: utilisation, timing, power, DRC, pr_verify, bitstream sizes
  vitis/                  size of the programs
  figures/                floorplans
  IMU_top_dfx_v2.xsa      hardware platform of the DFX design
requirements.txt          Python packages
```

Not in git: Vivado and Vitis build folders, the generated windows in `data/processed`, and the separate bitstreams. The bitstreams are inside the `BOOT.bin` images.

## 5. Reproduce

**Python side** (any computer, TensorFlow is only needed for the two training notebooks):
```
python -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
cd scripts && jupyter lab
```
Run the notebooks from the `scripts` folder, in this order:
1. `preprocessing_features.ipynb` makes `data/processed` (a few seconds, the IIR is a Python loop). It does the split, the filters, the windows and the augmentation, and checks that no recording is in two splits.
2. `cnn_training.ipynb` and `snn_training.ipynb` train three seeds for each of raw, FIR and IIR, evaluate on the validation person, save the best model per path to `models/`, and in their last sections write the integer weights and test vectors to `implementation/hls/` and run the C++ testbench (needs a C++ compiler on the path). The test set is switched off (`RUN_TEST = False`) until the design is final.

**Hardware side** (Windows, Vivado, Vitis and Vitis HLS 2026.1):
1. *HLS.* In Vitis create a component for each of `implementation/hls/cnn` and `implementation/hls/snn` with the `hls_config.cfg` in that folder (part `xc7z020clg400-1`, 10 ns clock). Run C simulation (it uses `tb.cpp` and `vectors.txt`, expect `300 cases, 0 mismatches`), C synthesis and package the IP. The packaged IPs from this project are the `.zip` files in `implementation/vitis_imu/cnn_kernel` and `implementation/vitis_imu/snn_kernel`.
2. *Vivado.* `implementation/vivado_read_imu/read_imu.xpr` holds the IMU path, the block designs `IMU_top`, `rp_nn_cnn` and `rp_nn_snn`, and the constraints. The floorplan of the partition is in the constraints file (`pblock_rp_nn_2`). The project file has paths of the machine it was made on; if it does not open, create a project from `read_imu.srcs` and add the two IP zips as an IP repository. `scripts/dfx_flow.tcl` runs the stages (set the Pblock properties, implement both configurations, reports, bitstreams) and expects the project to be open.
3. *Vitis.* Create a platform from `reports/IMU_top_dfx_v2.xsa` and an application from `implementation/vitis_dfx/dfx_swap_test/src` (only one file with `main`). The program uses the devcfg driver for the PCAP, no extra library.
4. *SD card.* The ready image is `boot/dfx/BOOT.bin`. To build one: `implementation/sd_boot/make_boot.bat` (needs `bootgen` from Vitis) with `boot.bif`. **The order in `boot.bif` matters:** with the partial bitstreams listed before the program the board stayed silent, with them after the program it boots.
5. Put `BOOT.bin` in the root of a FAT32 SD card (on a PYNQ card, keep a copy of the original first), set the boot jumper to SD, power on. The board prints at 115200 baud, 8N1 on its USB serial port.

**Using the board**
* `scripts/imu_recorder.ipynb`: monitor the IMU live (sample rate and a gravity check), then record takes with Record, Stop and Redo into `data/sessions`. To use a new session in training, add it to the session table in the preprocessing notebook and decide its split before looking at any result.
* `scripts/board_app.ipynb`: type a name, press Start, draw, read the three predictions (raw, FIR, IIR stream) of the model that is loaded; the button swaps CNN and SNN with DFX.
* Serial keys of the program: `g` start a gesture, `s` stop, `r f i` choose the stream, `q` sample stream on or off, `w` swap the model, `p` replay six stored windows on the loaded model, `t` status.
* Close any serial terminal before starting a notebook, only one program can use the port. If the board is attached to a virtual machine the host loses the serial port.

## 6. Hardware notes

| Block | Address | Size |
|---|---|---|
| BRAM controller (IMU ring buffer) | `0x4000_0000` | 16 KB |
| Accelerator control (CNN or SNN in the partition) | `0x4001_0000` | 64 KB |
| DFX GPIO | `0x4003_0000` | 64 KB |
| DDR as seen by the accelerators | `0x0000_0000` to `0x1FFF_FFFF` | 512 MB |

Accelerator registers (both IPs): `AP_CTRL` 0x00, window address 0x10 and 0x14, `filter_sel` 0x1C, `pred_out` 0x24, logits 0x40 to 0x4F (five int16, two per register).

**GPIO of the DFX controller.** Outputs: bit 0 decouple the control bus, bit 1 request shutdown of the DDR bus, bit 2 run (0 holds the partition in reset; the reset is the processor reset AND this bit). Inputs: bit 0 decouple status, bit 1 shutdown acknowledged.

**Swap sequence** (`dfx_core.h`, `dfx_swap`): wait until the running IP is idle, request shutdown of the DDR bus and wait for the acknowledgement (bursts in flight finish), decouple the control bus, hold the partition in reset, load the partial bitstream through the PCAP, release decouple and shutdown, release reset, check that the new module is idle, run the first stored window. The IMU samples keep arriving in the ring buffer during the swap (256 slots, about 2.5 s) and the PS processes the backlog in order afterwards, so the filter state stays continuous. The program prints the time of every phase, the number of samples that arrived and how many were lost.

**Partition constraints.** The Pblock is a hard region (`EXCLUDE_PLACEMENT`, `CONTAIN_ROUTING`, `SNAPPING_MODE`, `RESET_AFTER_RECONFIG`). `RESET_AFTER_RECONFIG` was needed to get the flip-flops without a reset input to their start values after a swap.

## 7. Data and privacy

The recordings are of four people. The names of the three other participants were replaced by `user1`, `user2` and `user3` in the folder names and in the files. The data is motion data of the hand only (no images or audio). The test person is a whole person who is not used for training or validation. Conclusions about new people are limited to the people and sessions listed above.

## 8. Open items

* Run the test set once for all six configurations (switch `RUN_TEST` on in the two training notebooks) and report precision and recall per class.
* Measure on the board and repeat: acquisition and windowing delay, filtering time, transfer, inference time of both IPs, output time, with the number of runs and the spread. The PMU counter bug that gave times 64 times too small is fixed in the program, the times have to be taken again.
* Measure the swap on the board: time of each phase, total downtime, samples buffered or lost, and the match of the six replayed windows with each model's reference.
* SNN trade-off study (encoding threshold or number of time steps against accuracy and spikes).
* Numbers for noise attenuation over a stated band for the filters.
* Live idle false detections, incomplete and unknown gestures, and robustness tests (speed, orientation), kept separate from the main test.
* Simulation of reset, framing and malformed samples for the IPs.
* Energy: only tool estimates are available.

## 9. Tools and AI assistance

Vivado, Vitis and Vitis HLS 2026.1, TensorFlow 2.22, Python 3. An AI assistant (Claude) was used to help write and review code, notebooks and this README. The recordings, the board tests and all measurements were done by the author.
