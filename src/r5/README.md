# Firmware of the Cortex-R5

The two R5 cores run in lockstep, without an operating system. Linux loads the firmware through remoteproc. `build_r5.sh` builds it in a few seconds.

| Folder | Content |
|---|---|
| `firmware/` | start-up, memory map, main loop, the per-slot functions, linker script |
| `lib/` | code and message formats that the R5 shares with the A53 programs |
| `oai/` | extracts of OAI's MAC: the R5 computes with the same code as OAI. `shim/` holds small stand-ins for OAI headers |
| `overlay/` | device-tree overlay for remoteproc |

What it does in every slot. The short names appear in file names (`r5s1_ext.c` = S1) and in log lines:

| Name | Function | Effect in the released configuration |
|---|---|---|
| S0 | read the decoded grants, build the PDSCH job | |
| S1 | build the PDCCH job and the HARQ-ACK job | |
| S2 | **send the PDCCH and PDSCH jobs to the fabric** | active: the A53 sends only what the R5 leaves out |
| S3 | compute the PDCCH job templates from OAI's configuration | active |
| S4 | copy the DCI records, a fallback for the A53 | active |
| S5, UL-1 | build the PUSCH job of an uplink grant | comparison only |
| S6, UL-2 | build the MAC PDU of an uplink grant | comparison only |
| A4 | move the consumer index of the R5's receive ring | active |

Memory: code and data in the tightly coupled memories, the uplink functions in 128 KiB of on-chip memory (0xFFFC0000), data exchange in a fixed DDR region.
The firmware writes two kinds of fabric registers only: the producer index of its job ring and the consumer index of its record ring.
