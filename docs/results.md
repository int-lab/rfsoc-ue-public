# Results

**Conditions of all tables:** version 2.0, over the air in a shielded room, OAI v3.0.0 gNB with the patch of `gnb/` and a commercial O-RAN radio unit, band n78, 100 MHz if not said otherwise, K2 = 2, K1 >= 4.
Traffic with iperf3. "First-transmission errors" = share of blocks that needed a second transmission. "Lost blocks" = blocks that failed four times (RLC then repeats the data).

## Throughput
| Test | Down, Mbit/s | Up, Mbit/s | Length | Result |
|---|---|---|---|---|
| **UDP, both directions at the same time** | **200** | **40** | **10 min** | held, one connection |
| UDP, both directions at the same time | 100 | 40 | 15 min | held, one connection |
| UDP, down alone | 225 | - | 60 s | held in 3 of 3 runs |
| UDP, up alone | - | 57 | 60 s | 60 offered |
| TCP, down alone | 188 | - | 60 s | other runs: 163 to 209 |
| TCP, up alone | - | 56 | 60 s | other runs: 54 to 60 |
| TCP, both without a limit | 161 | 16 | 5 min | connection held, the uplink gets too little |

## 40 MHz
The same programs and settings, 40-MHz cell (106 PRB), TCP with 30 to 38 s per run:

| | Down, Mbit/s | Up, Mbit/s |
|---|---|---|
| TCP, one direction alone | 133 (132 to 134, 3 runs) | 26 (2 runs) |
| UDP, both at the same time, 5 min | 40, 0 packets lost | 8, 0 packets lost |

Round-trip time, idle: 21.7 ms. The downlink works at the highest modulation level nearly all the time: here the radio link is the limit, not the board.
During downloads at full speed some uplink blocks are lost and repeated by RLC; the cause is not found.

## Comparison on the same cell
The same gNB, radio unit, cell and position, one UE at a time, one PDSCH layer for every UE (`maxMIMO_layers 1`). The second UE is a commercial 5G phone; the third is OAI's software UE (nrUE v3.0.0) on a USRP X300 (CBX-120 daughterboard, GPS-disciplined clock) with a 16-core desktop PC (AMD Ryzen 9 5900XT).

| 100 MHz | this UE | phone, one layer | USRP X300 + OAI nrUE |
|---|---|---|---|
| TCP down, mean (runs) | 184 (4; 188 with the normal two-layer gNB setting, table above) | 260 (3) | 252 (3) |
| TCP up, mean (runs) | 56 (3) | 66 (1) | 23 (3) |
| UDP both directions at once, 10 min | 200 + 40, held | 200 + 40, held | 200 + 20, held (its uplink holds about 24) |
| UDP down alone, 60 s | 225 in 3 of 3 runs | not measured | 225 in 3 of 3 runs |
| Round-trip time idle / during a TCP download | 21.0 / 73.9 ms | 20.7 / 37.1 ms | 27.2 / 39.0 ms |

| 40 MHz | this UE | phone, one layer | USRP X300 + OAI nrUE |
|---|---|---|---|
| TCP down / up, mean | 133 / 26 | 125 / 26 | 102 / 19 |
| UDP 40 + 8 at once, 5 min | 0 packets lost | not measured | 0 packets lost |
| Round-trip time idle / during a TCP download | 21.7 / 134.6 ms | 20.9 / 129.2 ms | 27.5 / 242 ms |

What differs between the UEs:
- **Processing time.** This UE and the phone answer the gNB within K1 >= 4 / K2 >= 2 slots. OAI's software UE needs 6 (`min_rxtxtime 6`, K1 >= 6). This costs no downlink slot: the gNB's K1 set is then {6, ..., 13}, so the first downlink slot of a period is acknowledged with K1 = 9, and the gNB log shows about 1,600 downlink blocks per second for both this UE and the X300 at 40 MHz (all three downlink slots and the special slot).
- **Modulation table.** OAI's software UE (v3.0.0) does not announce 256-QAM in the downlink, so the gNB serves it from the 64-QAM table (MCS 28, 6 bits per symbol), whereas this UE uses the 256-QAM table (MCS 27, 8 bits per symbol). This explains the X300's lower downlink at 40 MHz: 6/8 = 0.75, measured 102 / 133 = 0.77.
- **The X300's settings.** OAI nrUE v3.0.0 with OAI's own two later fixes for the first access at 100 MHz (commits `e4c7227`, `92d2e7a`; without them v3.0.0 does not attach at 100 MHz), `ue-capability-rx2tx` 5 at 40 MHz and 6 at 100 MHz (each the best value), a 26 dB attenuator in front of its receiver (the cage overdrove it), its decoder threads on 10 isolated CPU cores.
- **The X300's uplink at 100 MHz** is limited by its modulation level, not by its signal: about 2.5 % of its uplink blocks fail at any modulation level, and the gNB (next paragraph) raises the level only below 1 %.
- **Downlink of this UE at 100 MHz:** the radio link would carry more (the phone and the X300 reach about 250); the records point to packet delivery on the ARM cores: the TCP download is slow while the thread that hands packets from PDCP to Linux shares a busy core, and fast while it runs on another (not yet confirmed by a controlled experiment; see "Limits").

**gNB settings that matter for these numbers** (OAI's names; our value, OAI's default in brackets):
- `dl_bler_target_lower` / `upper` and `ul_bler_target_lower` / `upper`: **0.01 / 0.05** (0.05 / 0.15). The gNB raises the modulation one step only while fewer than 1 % of the first transmissions fail, and lowers it above 5 %. This favours few retransmissions over throughput; with OAI's defaults all UEs would reach higher modulation levels, with more retransmissions.
- `pusch_TargetSNRx10` / `pucch_TargetSNRx10`: **170 / 230** (200 / 150). Uplink power control: every UE arrives at about 17 to 18.5 dB.
- `force_UL256qam_off` = 1, `ul_max_mcs` 28; one PDSCH layer; `min_rxtxtime` 2 with a K1 floor of 4 for this UE and the phone (OAI's gNB with the patch of `gnb/`).

## Reliability under load
| | 200 + 40, 10 min | 100 + 40, 15 min |
|---|---|---|
| First-transmission errors, down | 0.020 % | 0.093 % |
| First-transmission errors, up | 1.86 % | 1.72 % |
| Lost blocks, down / up | 0 / 26 | 1 / 0 |
| Lost packets, up | 0.0074 % | 0 of 3.75 million |
| Lost packets, down | none on the radio link; 0.03 % in the test program's buffer on the board | none on the radio link; 1 % in the test program's buffer |

The gNB raises the modulation until 1 to 5 % of the first transmissions fail (`*_bler_target_lower/upper` 0.01 / 0.05; OAI's default is 0.05 / 0.15). The error rates therefore also show how the gNB chooses, not only how good the UE is.

## Delay
| Round-trip time to a server behind the core | Mean | Median | 99 % below | Maximum |
|---|---|---|---|---|
| idle, 562 pings | 21.8 ms | 21.8 ms | 24.8 ms | 25.6 ms |
| during a full-speed TCP download, 100 pings (3 lost) | 73.9 ms | | | 113 ms |

Most of the idle time is outside the UE: the gNB lets a UE ask for a grant only every 5 ms, and the gNB, the core and the server add their part.

| Inside the UE (100 + 40 Mbit/s, 15 min) | Median | 99.9 % below |
|---|---|---|
| End of the control channel -> grant known to the R5 | 0.104 ms | 0.124 ms |
| End of the data channel -> checked block in the A53's memory | 0.286 ms | 0.572 ms |
| the same, large blocks (30 or more code blocks) | 0.573 ms | 0.823 ms |
| Grant -> uplink data block ready, blocks of 16 kB or more | 0.132 ms | 0.135 ms |

No acknowledgement missed its time (0 of 589,708).

## Start
| | |
|---|---|
| `ue20 start` until ready | about 110 s |
| airplane mode off until ready | 91 to 95 s (once 121 s); about 67 s with `AIRPLANE_FAST=yes` |
| restart of the board until ready, with `ue20 boot on` | about 4 min |

## Limits
| Limit | What is known |
|---|---|
| Overload | 275 + 40 and 300 + 60 Mbit/s lose the connection; 250 down alone loses it within seconds. The ARM cores are then too slow. The UE connects again by itself in about 2 min |
| Near the limit | 200 down alone was lost in 1 of 4 runs of 60 s. The cause is not found |
| Both directions with unlimited TCP | the uplink gets only a small part |
| Downlink alone, TCP | changes between above 200 and 100 to 150 Mbit/s; the cause is not found |
| Router mode | tested up to 100 + 40 Mbit/s for 60 s; 150 + 40 and a full-speed download are too much |
| Two cells | one gNB, TDD pattern DDDSU, 100 MHz around 3700.02 MHz and 40 MHz around 3699.99 MHz |
| Length | longest runs of this version: 15 min with 100 + 40, 10 min with 200 + 40 |
| After every attach | about 14 to 20 unused uplink slots and 3 to 4 lost blocks; RLC repeats the data |
| gNB start | in about 1 of 40 starts of the gNB the UE found no readable cell until the gNB was started again |
