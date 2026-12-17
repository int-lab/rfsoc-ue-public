# Third-party software and licences

Our own work is under the Apache License 2.0 (`LICENSE`). The parts below have their own licences. This page is information, not legal advice.

| Part | Where | Licence |
|---|---|---|
| **OpenAirInterface (OAI) v3.0.0**, changed: the UE program and its libraries | release file: `ue20_pkg/ue/oaib_arm/` (`nr-uesoftmodem`, `libldpc*.so`, `libdfts.so`, `libparams_libconfig.so`, `librfsimulator.so`) | CSSL v1.0, `LICENSES/CSSL-1.0.txt` |
| OAI functions compiled into the R5 program | release file: `ue20_pkg/r5/ue_r5_s2.elf` | CSSL v1.0 for these functions |
| Source files that come from OAI and were changed, patches | `gnb/`, and the files in `src/` that say so in their header | CSSL v1.0 |
| The UE's capability file, from OAI | `deploy/ue20_pkg/ue/uecap_ports1.xml` | CSSL v1.0 |
| iptables 1.8.10 and its libraries, unchanged, Ubuntu package `1.8.10-3ubuntu2` (router mode only, run as a program of its own) | release file: `ue20_pkg/cpe/` | GPL-2.0, `LICENSES/GPL-2.0.txt`; authors in `deploy/ue20_pkg/cpe/COPYRIGHT` |
| libconfig 1.5 (`libconfig.so.9`), unchanged, from Ubuntu 24.04 | release file: `ue20_pkg/ue/oaib_arm/` | LGPL-2.1, `LICENSES/LGPL-2.1.txt` |
| lksctp-tools (`libsctp.so.1`), unchanged, from Ubuntu 24.04 | release file: `ue20_pkg/ue/oaib_arm/` | LGPL-2.1, `LICENSES/LGPL-2.1.txt` |
| GNU C library, linked into one program of ours | release file: `ue20_pkg/r5/r5s2_agent` (static) | LGPL-2.1. The program's source is in `src/`, so you can link it again with another C library |
| AMD IP: RF Data Converter, SD-FEC, DDR4 memory controller, FFT, AXI DataMover, Zynq UltraScale+ processing system, clocking wizard, block memory generator, AXI and AXI-Stream infrastructure (SmartConnect, crossbar, clock converters, register slices, FIFOs, block RAM controllers, GPIO, resets) and small utility blocks | compiled into the bitstream `ue_20bc.bit`; `src/` holds only their configuration | AMD's licence terms. For a rebuild you need your own Vivado and an SD-FEC licence key |

## What the licence of OpenAirInterface means for you
- You may use, change and pass on the OAI parts. Give every recipient a copy of `LICENSES/CSSL-1.0.txt`, keep OAI's notices and mark your changes.
- **Its free patent licence covers study, testing and research only.** For any other use you must be ready to negotiate patent licences with the holders (CSSL v1.0, section 3).
- The OAI parts in this repository and in the release file **have been changed** by the RFSoC UE project: hooks for the fabric, a radio driver, changes in locking and thread
  placement. OAI v3.0.0 itself contains more third-party parts; they are listed in `LICENSES/OpenAirInterface-NOTICE.txt`, their licence
  texts are `LICENSES/BSD-2-Clause.txt`, `BSD-3-Clause.txt`, `MIT.txt` and `LICENSE`.

## Source code of the GPL and LGPL parts
The files are the unchanged binaries of Ubuntu 24.04 (arm64). The source of iptables is on the same releases page: `iptables-1.8.10-3ubuntu2-source.tar` (Ubuntu's source
package, unchanged). The sources of the two libraries are the Ubuntu source packages `libconfig` and `lksctp-tools` of the release "noble" (https://packages.ubuntu.com/source/noble/). The LGPL libraries are separate files: you can replace them by your own builds.

## Used but not shipped
PYNQ v4.0.0 (the board's SD card image), Vivado and Vitis HLS 2025.2, OpenAirInterface's source tree, the gNB, the 5G core, the radio unit's software.
