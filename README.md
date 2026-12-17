# RFSoC UE: a 5G phone's modem on one FPGA board

RFSoC UE is a complete 5G NR user equipment (UE) on **one AMD RFSoC 4x2 board**. No PC is needed while it runs. The physical-layer work of every slot runs in the FPGA fabric, the per-slot
control runs on the board's real-time cores (Cortex-R5), and the protocol stack of [OpenAirInterface](https://openairinterface.org) (OAI) v3.0.0 runs on its ARM cores
(Cortex-A53) under normal Linux. One command connects it to a 5G network: `sudo ue20 start`.

**Author:** Qiang Liu, University of Nebraska-Lincoln

It is made for research on 5G networks where a real UE is needed that can be opened, measured and changed.

![Architecture: FPGA fabric, R5 and A53 on one board](docs/figures/architecture.png)

## Key features
- 5G standalone (SA), band n78, 30 kHz, **100 MHz and 40 MHz** (found automatically), one transmit and one receive antenna
- **all physical-layer work of every slot in the fabric**: FFT, control-channel search, data channel with the hard LDPC decoder (SD-FEC), HARQ combining, uplink data, control and
  random access. The first cell search, the reading of the broadcast information and the measurement of the received power run in OAI on the ARM cores
- uplink data 2 slots (1 ms) after the grant: the fabric builds the data block itself
- acknowledgement bits made by the fabric from its own decoder result
- a device, not a lab set-up: settings file for the SIM values, airplane mode, start at power-on, display, automatic reconnection
- optional router mode: a PC on the board's network port reaches the internet through the UE (experimental)

## Results
Over the air, OAI gNB with a commercial O-RAN radio unit, 100 MHz if not said otherwise, one antenna each way. Details, conditions, limits and a comparison with a commercial phone and OAI's software UE on a USRP X300: [docs/results.md](docs/results.md).

| | Down | Up |
|---|---|---|
| UDP, both directions at the same time, 10 minutes | **200 Mbit/s** | **40 Mbit/s** |
| UDP, one direction alone, 60 s | 225 Mbit/s | 57 Mbit/s |
| TCP, one direction alone, 60 s | 188 Mbit/s | 56 Mbit/s |
| TCP in a 40-MHz cell, one direction alone, 30 s | 133 Mbit/s | 26 Mbit/s |

From the start command to "ready": about 2 minutes. Idle round-trip time to a server behind the core network: 21 ms.

## Known limits
- Tested with **two cells of one OAI gNB**: n78, 100 MHz around 3700.02 MHz and 40 MHz around 3699.99 MHz, TDD pattern DDDSU.
- The gNB needs a **small patch** (in [gnb/](gnb/)): acknowledgements not earlier than 4 slots while uplink data comes after 2.
- The board needs an external **10 MHz reference**.
- More than about 200 + 40 Mbit/s overloads the ARM cores. The UE can then lose the connection; it connects again by itself in about 2 minutes.
- Router mode: up to about 100 + 40 Mbit/s.

## How it is built
```
            antennas
               |
  +------------v-------------------------------- one RFSoC 4x2 board ---+
  |  RF converters   <- 10 MHz reference                                |
  |  FPGA fabric     physical layer of every slot, ACK bits             |
  |       | DMA rings                                                   |
  |  Cortex-R5       downlink jobs of every slot                        |
  |  Cortex-A53      OAI: first cell search, broadcast, received power, |
  |                  MAC, RLC, PDCP, RRC, NAS, SIM; Linux; ue20         |
  +---------------------------------------------------------------------+
```
More: [docs/architecture.md](docs/architecture.md).

## Quick start
You need an RFSoC 4x2 with the PYNQ v4.0.0 SD card image, a 10 MHz reference, two antennas and a gNB as described in [docs/network.md](docs/network.md).

1. Download `rfsoc-ue-2.0-deploy.zip` from the releases page, copy it to the board and unpack it there:
   `python3 -m zipfile -e rfsoc-ue-2.0-deploy.zip .`
2. `cd rfsoc-ue-2.0-deploy`, then `sudo bash install.sh --check` and `sudo bash install.sh --install`
3. `sudo reboot`
4. `sudo ue20 config edit`: type the SIM values and the data network name
5. `sudo ue20 start`: after about 2 minutes `READY <IP address> 100 MHz`

Step by step, with wiring and expected output: [docs/getting-started.md](docs/getting-started.md). Every day: [docs/user-guide.md](docs/user-guide.md).

## What is where
| Folder | Content |
|---|---|
| [docs/](docs/) | getting started, user guide, network, architecture, results, building from source |
| [deploy/](deploy/) | everything that goes onto the board. Texts are in git; the bitstream and the programs are in the release file |
| [gnb/](gnb/) | the patch for the OAI gNB and an example configuration |
| [src/](src/) | sources: fabric cores, block design, R5 program, OAI changes ([docs/building.md](docs/building.md)) |
| [LICENSES/](LICENSES/) | licence texts |

## Safety
The board transmits without an output filter. Use it in a shielded room or with cables and attenuators, or with a licence for the frequency.

## Citation
If you use this work, please cite it: [CITATION.cff](CITATION.cff). A paper is in preparation.

## Licence
Our own work: Apache License 2.0 ([LICENSE](LICENSE)). The files and programs that come from OpenAirInterface stay under its licence, CSSL v1.0, **whose free patent licence covers
study, testing and research only**. AMD's IP is part of the bitstream under AMD's terms; it is not shipped as source. All parts: [THIRD-PARTY-NOTICES.md](THIRD-PARTY-NOTICES.md).
