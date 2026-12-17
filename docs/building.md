# Building from source

You do not need this to use the UE: the release file contains everything ([getting-started.md](getting-started.md)). Build from source to change something.

**What has been tested.** All released programs and the bitstream were built in the author's workspace. From the sources in this repository:

| Part | Built from this repository? | Result |
|---|---|---|
| Tests of the cores on a PC (`src/sim`) | yes | 11 of 11 pass |
| R5 firmware and device-tree overlay (`src/r5`) | yes | same machine code as the released firmware: if both are compiled with line numbers switched off, the two images are byte-identical. The overlay is identical |
| A53 programs (`src/a53`) | yes | complete build, all checks pass. 47 527 of 47 548 symbols of `nr-uesoftmodem` have the same name and size as in the released program; the others are five functions with changed log texts or line numbers, and linker veneers. Not yet run on a board |
| HLS cores (`src/fpga/hls`) | **not yet** | the C++ code is the code of the released cores, checked token by token; only comments and file names differ |
| Bitstream (`src/fpga/vivado`) | **not yet** | the block design, constraints and settings are those of the released bitstream, but the project was never created from these scripts. Expect to fix small things |

For the A53 test, an existing copy of the board's libraries and a local copy of OAI v3.0.0 were used: `fetch_sysroot.sh` and the download in `get_oai.sh` have not been run yet.

The programs you build are not byte-identical to the released ones: log and assert calls contain line numbers, and the comments of the sources were shortened for this repository.

## 1. Tools
| Tool | Version used | For |
|---|---|---|
| Linux PC | Ubuntu 24.04, 32 GB memory, 60 GB free disk for the bitstream, 5 GB for the rest | all |
| AMD Vivado and Vitis (with HLS) | **2025.2**; the licence must cover the XCZU48DR | bitstream; the cross compilers for the R5 and the A53 come with Vitis |
| AMD SD-FEC licence key | feature `sd_fec` | bitstream only |
| Board files of the RFSoC 4x2 | `realdigital.org:rfsoc4x2:part0:1.0` | bitstream only |
| g++ 13, cmake 3.28, ninja, patch, git, rsync, curl, python3, patchelf, dtc | from Ubuntu | A53, R5 |

The scripts expect AMD's tools in `/tools/Xilinx/2025.2`; set `XILINX` for another place. Everything that is built goes to `src/build/`, which git ignores.

## 2. Order
The three parts do not depend on each other. If you change only one of them, build only that one.

```
tests on the PC      src/sim/run_tests.sh                                          1 min
R5 firmware          src/r5/build_r5.sh                                            5 s
A53 programs         fetch_sysroot.sh -> get_oai.sh -> build_ue.sh                 5 to 10 min on 4 cores, plus the copy from the board
bitstream            build_hls.sh -> build.tcl -> close_timing.tcl                 about 5 to 7 hours
```

## 3. Tests on the PC
```
cd src/sim
HLS_INCLUDE=/tools/Xilinx/2025.2/Vitis/include ./run_tests.sh
```
Expected last line: `11 passed, 0 failed`.

## 4. R5 firmware
```
cd src/r5
./build_r5.sh
```
Expected: `ue_r5_s10c.elf` with about 133 500 bytes of text, and `r5fss_lockstep_ocm.dtbo` (1294 bytes) in `src/build/r5/`.

## 5. A53 programs
```
cd src/a53/build
BOARD=xilinx@<address of the board> ./fetch_sysroot.sh     # copies headers and libraries from the board, about 1.1 GB; the board is only read
./get_oai.sh                                              # OAI v3.0.0 from its git server + our patch
./build_ue.sh                                             # about 10 000 files
```
- `fetch_sysroot.sh` needs ssh login with a key, and the SIMDE headers. OAI's own `cmake_targets/build_oai -I` installs them in `/usr/include/simde`.
- The board must run the PYNQ v4.0.0 image: the programs use its libraries.
- Expected at the end: `CHECK PASS` and the directory `src/build/a53/install/`.

Log texts of a program built here differ a little from those of the released program. The tools in `deploy/` read only lines that are the same in both.

## 6. Bitstream
```
source /tools/Xilinx/2025.2/Vitis/settings64.sh
cd src/fpga/hls
JOBS=4 ./build_hls.sh                                     # 57 IP cores in src/build/hls/ip; about 25 minutes of synthesis in sum
cd ../vivado
export BOARD_FILES=<directory with the board files>
vivado -mode batch -source build.tcl -tclargs ../../build/fpga ../../build/hls/ip
vivado -mode batch -source close_timing.tcl -tclargs ../../build/fpga
```
Times of the released build on a PC with 4 threads for Vivado: synthesis of all IP 1 h 55 min in sum (`VIVADO_JOBS` run at the same time), implementation 1 h 40 min, timing closure
2 h 20 min. Memory of the implementation: 12.3 GB.

Expected checks:
- Synthesis finds all 57 cores in the version that the block design names. A missing core stops `block_design.tcl` with a list.
- The log of `place_design` has no "No cells matched" for the constraints in `floorplan.xdc`.
- **Timing closes barely.** In the released build the implementation ended with -0.41 ns, and `close_timing.tcl` reached +0.017 ns as the worst slack of all clocks in its second
  round. Another tool version, or any change of a core, can need more rounds or another placement directive. Never use a bitstream with a negative slack.
- Use of the device: 62 % of the LUTs and 76 % of the UltraRAM; 93 % of the slices are occupied at least in part.

If you change the registers of a core, take the new offsets from the generated files `x<core>_hw.h` into `deploy/radio/ue_9a_regs.py`
([src/board](../src/board/README.md)).

## 7. Putting your build on the board
The installer uses these names. Replace the file in the unpacked release package, then run `install.sh` again. The installer checks every file, so also write the new checksum into the
lists: `SHA256SUMS`, for files in `ue20_pkg/` also `ue20_pkg/MANIFEST.md5`, for files in `radio/` also `ue20_pkg/run/ue_20a.sha256`.

| You built | Name in the package |
|---|---|
| `src/build/r5/ue_r5_s10c.elf` | `ue20_pkg/r5/ue_r5_s2.elf` |
| `src/build/r5/r5fss_lockstep_ocm.dtbo` | `ue20_pkg/r5/r5fss_lockstep_h0.dtbo` |
| `src/build/a53/install/r5s2_agent` | `ue20_pkg/r5/r5s2_agent` |
| `src/build/a53/install/oaib_arm/*` | `ue20_pkg/ue/oaib_arm/` |
| `src/build/fpga/close/ue_fabric.bit`, `.hwh` | `radio/ue_20bc.bit`, `.hwh` |

The R5 firmware, the agent and `nr-uesoftmodem` share message formats (`src/r5/lib/`). If you change one of these formats, rebuild and replace all three.
