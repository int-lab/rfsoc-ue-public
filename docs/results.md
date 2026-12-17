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

## Reliability under load
| | 200 + 40, 10 min | 100 + 40, 15 min |
|---|---|---|
| First-transmission errors, down | 0.020 % | 0.093 % |
| First-transmission errors, up | 1.86 % | 1.72 % |
| Lost blocks, down / up | 0 / 26 | 1 / 0 |
| Lost packets, up | 0.0074 % | 0 of 3.75 million |
| Lost packets, down | none on the radio link; 0.03 % in the test program's buffer on the board | none on the radio link; 1 % in the test program's buffer |

The gNB raises the modulation until 1 to 5 % of the first transmissions fail. The error rates therefore also show how the gNB chooses, not only how good the UE is.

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
