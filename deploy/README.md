# Everything that goes onto the board

The texts are here in git. The binaries (bitstream, R5 program, OAI's UE) are only in the release file `rfsoc-ue-2.0-deploy.zip`, which has the same folders.

| Path | What | On the board |
|---|---|---|
| `install.sh` | check, install, take back | runs from the unpacked package |
| `boot/` | makes the device tree with the memory for the R5; the boot entry | `/boot/system-r5f.dtb`, `/boot/extlinux/extlinux.conf` |
| `radio/` | bitstream `ue_20bc.bit` + `.hwh`, radio daemon `ue_radiod.py` and its modules | `/home/xilinx/ue_20a` |
| `ue20_pkg/ue20` | the command | `/opt/ue20`, `/usr/local/bin/ue20` |
| `ue20_pkg/ue20.conf.example`, `ue20.service` | settings file, start at power-on | `/etc/ue20/ue20.conf`, systemd |
| `ue20_pkg/ue/` | OAI's UE for the A53 with its libraries, the radio library `librfsoc_ue.so`, the UE's capability file | `/opt/ue20/ue` |
| `ue20_pkg/r5/` | R5 program, its helper on the A53, the scripts that start and stop it | `/opt/ue20/r5` |
| `ue20_pkg/radiod/` | settings of the radio daemon | `/opt/ue20/radiod` |
| `ue20_pkg/run/` | command line and environment of the UE program, cell profiles, checksums | `/opt/ue20/run` |
| `ue20_pkg/tools/` | safety rules, display, router, CPU isolation | `/opt/ue20/tools` |
| `ue20_pkg/cpe/` | iptables for the router mode | `/opt/ue20/cpe` |
| `make_package.sh` | packs the release file (on a PC, needs the binaries) | - |

## Names that look odd
Programs find each other by these names, so they stay as they are:

| Name | Meaning |
|---|---|
| `ue_20a`, `ue_20bc` | the folder of the radio daemon; the bitstream of version 2.0 |
| `ue_r5_s2.elf`, `r5s2_agent`, `r5s2_*` | the R5 program of version 2.0, its helper, its files |
| `r5f` | the boot entry with the memory for the R5 (Cortex-R5F) |
| `c1_watch.py`, `c1_stats.py`, `c1s7_board.sh`, `C1_*` | safety rules and start tables of the uplink path in the fabric |
| `R5S1_APPROVED_A1=yes`, `R5S1_APPROVED_A2=yes` | two safety switches: the R5 side may read its ring / may send jobs. `ue20` sets them |
| `STEP <name> OK` | the last line of every board script; `ue20` reads it |
| `/dev/shm/v10` | the folder in memory where the UE program runs |
| `*.frozen` | the files that stay in `ue_20a` while no UE runs |
