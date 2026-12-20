# Architecture on one page

Details will be in the paper.

![RFSoC-UE architecture: PL, R5 and A53 with DMA rings R and A](figures/architecture.png)

## Three kinds of processors
The rule: the shorter the deadline, the closer to the antenna.

| Where | Deadline | What runs there |
|---|---|---|
| **FPGA fabric** | microseconds | the signal processing of every slot in both directions, the uplink data block, the acknowledgement bits |
| **Cortex-R5**, two cores in lockstep, no operating system | one slot (0.5 ms) | tells the fabric in every slot which control and data channels to decode |
| **Cortex-A53**, four cores, normal Linux | milliseconds | OAI's protocol stack, first cell search, broadcast information, received power, uplink control job, user traffic, supervision |

```
  antennas      10 MHz
   |    |         |
 +-v----v---------v---- FPGA fabric ------------------------------------------------------+
 | RF converters, time base (sample, slot, frame)                                         |
 | down: FFT -> control channel: search + polar decoder -----> records of the grants ---+ |
 |          \-> data channel: equaliser -> HARQ combining (DDR4) -> LDPC (SD-FEC) -> CRC | |
 |          \-> channel measurement (CSI-RS)                        |  ACK bit           | |
 | up:   IFFT <- control, random access, sounding <-----------------+                    | |
 |       IFFT <- data: LDPC encoder (SD-FEC) <- data block <- grant <--------------------+ |
 +------^-------------------------------------------^---------------------------------------+
        | DMA ring: jobs, grants                    | DMA ring: decoded blocks, records, uplink data
 +------v------ Cortex-R5 ------+          +--------v--------- Cortex-A53, Linux --------------------+
 | downlink jobs of every slot  |<-config--| OAI v3.0.0: MAC, RLC, PDCP, SDAP, RRC, NAS, software SIM |
 +------------------------------+          | ue20: start, stop, settings, display, supervision        |
                                           | oaitun_ue1: the IP interface for your programs           |
                                           +----------------------------------------------------------+
```

## Which function runs where
![Which function runs on the fabric, the R5 and the A53](figures/partition.png)

| Function | Fabric | R5 | A53 |
|---|---|---|---|
| Radio, sampling, FFT / IFFT | yes | | |
| First cell search, broadcast channel, system information | passes on samples and, later, the subcarriers of the SSB slot | | yes (OAI) |
| Received power (SSB) | | | yes (OAI) |
| Channel measurement (CSI-RS) | sums over the reference signals | | job; quality, rank and report (OAI) |
| Control channel (PDCCH) | search and decoding | job | meaning of the grants (OAI) |
| Downlink data (PDSCH) | everything up to the checked block | job | |
| HARQ acknowledgement bit | yes | | which bits exist (OAI) |
| Uplink data (PUSCH) | from the grant to the antenna | | puts the waiting data into the fabric's memory before the grant |
| Uplink control (PUCCH), CSI report | encoding and sending | | content and job |
| Random access, sounding | signal | | when (OAI) |
| MAC, RLC, PDCP, SDAP, RRC, NAS, SIM | | | yes (OAI) |
| Timing advance | applied | | decided (OAI) |
| Frequency offset | applied | | measured once after the cell search |

## Two time-critical paths
![The two time-critical paths: (a) downlink grid capture during control decoding, (b) uplink payload staging before the grant](figures/time_critical_paths.png)

- **Acknowledgement.** The fabric checks each decoded block and writes the result into the prepared control channel just before it is sent. If a block is not decoded in time,
  it sends "not received".
- **Uplink data.** The A53 places waiting data in the fabric's memory ahead of time. When a grant arrives, the fabric builds the MAC block, with OAI's own packing rules,
  encodes it and sends it 2 slots later. OAI then gets a record of what was sent.

## Programs on the board
| Program | Where | Task |
|---|---|---|
| `ue20` | `/opt/ue20` | the one command; starts, watches and stops everything |
| `ue_radiod.py` | `/home/xilinx/ue_20a` | loads the bitstream, sets clocks and converters, allocates the DMA rings |
| `ue_r5_s2.elf` | `/opt/ue20/r5` | the R5 program |
| `r5s2_agent` | `/opt/ue20/r5` | gives the R5 its configuration from OAI |
| `nr-uesoftmodem`, `librfsoc_ue.so` | `/opt/ue20/ue` | OAI's UE with our changes, and our radio library |
| `c1_watch.py` | `/opt/ue20/tools` | safety rules: a difference between fabric and OAI stops the UE |

The fabric uses 62 % of the LUTs, 40 % of the registers, 48 % of the block RAM, 76 % of the UltraRAM, 9 % of the DSP slices and 3 of the 8 SD-FEC blocks.
