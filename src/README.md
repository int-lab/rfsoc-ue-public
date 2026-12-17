# Sources

Everything that is needed to rebuild the programs and the bitstream of RFSoC UE 2.0, except AMD's tools and OpenAirInterface (OAI), which a script fetches. How to build:
[../docs/building.md](../docs/building.md).

| Folder | Content | Result of the build |
|---|---|---|
| [fpga/hls/](fpga/hls/) | 57 cores in C++ for Vitis HLS | IP cores |
| [fpga/rtl/](fpga/rtl/) | small Verilog modules between the cores | |
| [fpga/vivado/](fpga/vivado/) | block design, constraints, floorplan, build scripts | bitstream `ue_20bc.bit` |
| [r5/](r5/) | firmware of the Cortex-R5 | `ue_r5_s2.elf`, device-tree overlay |
| [a53/](a53/) | changes to OAI, the software between OAI and the fabric, the radio plugin, the R5 agent | `nr-uesoftmodem`, `librfsoc_ue.so`, `r5s2_agent` |
| [board/](board/) | note on the radio daemon (Python, its source is what is installed) | |
| [sim/](sim/) | tests of cores on a PC, no board and no licence needed | |

## Words used in the sources
| Word | Meaning |
|---|---|
| board, host | the fabric with its daemon; the software side (the A53) |
| job | a message that tells a stage of the fabric what to do in one slot |
| record | a message from the fabric with a result |
| authority | the fabric's result is used |
| shadow | the fabric works, OAI too; the results are only compared |
| T, T(n) | start of slot n at the antenna connector |
| P1 ... P13 | the numbered places in OAI where our hook functions are called (`a53/glue/oai_side/ue_fab_hooks.h`) |
| F-ACK | the fabric writes the HARQ-ACK bit into the PUCCH itself (core `ue_fack`) |
| F-PUSCH | the fabric answers an uplink grant itself (cores `ue_ulstage`, `ue_ulgrant`) |
| staging | uplink data placed in the fabric's memory before a grant |
| H1 ... H11 | the numbered places in OAI's MAC where the F-PUSCH hooks are called (same file) |
| RE-only state | the plugin reads resource elements only, no time samples any more (`RE_ST_S2`, options `s2_...`) |
| early slot, early read | a slot that OAI gets before its last sample (`rfsoc_ue_early.h`); the late samples come from the fabric as resource elements |
| stored-TB rule | a stored uplink transport block is valid only while it is the newest one of its HARQ process |
| C6 | the rule which OFDM symbols the fabric still sends to OAI as resource elements (the "host mask"; early mask = in force from the first slot) |
| `u5_`, `u6_`, `u7_`, `u8_` | file prefixes of the software: PDSCH, PDCCH, uplink, measurements |
| `du_` | cores taken from the author's O-RAN distributed unit; they do the same work in the UE |

Files of OAI origin have the licence line `LicenseRef-CSSL-1.0` in their header and are listed in [THIRD-PARTY-FILES.tsv](THIRD-PARTY-FILES.tsv). All other files: Apache-2.0.

## Files that comments name but that are not here
A few comments name generators and test benches that are not part of this repository, for example `u5_job.py`, `u7_job.py`, `u6_tables.py`, `fp_gen.c`, `tb_ulgrant.cpp` and `tb_fpusch.cpp`. Nothing here needs them: the
files that they produced (tables, models, extracts) are included.
