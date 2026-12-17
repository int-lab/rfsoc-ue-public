# HLS cores

One directory per core: the source, its private headers and one configuration file per IP core. Shared headers are in `common/`. Core names, versions and ports are those of the
released bitstream. `build_hls.sh` synthesises and packages the cores. Tests: [../../sim/](../../sim/).

Most cores are clock-by-clock state machines: one call of the function is one clock (`ap_ctrl_none`, II 1), and they never wait for an output. The others do one job per start.

## Radio front end
| Core | Version | Clock (MHz) | Task |
|---|---|---|---|
| `ue_time` | 1.0 | 122.88 | Time base of the fabric: sample counter, start, common control bits. |
| `ue_hb` | 1.0 | 122.88 | Half-band filters for 40 MHz (decimation by 2 and interpolation by 2). |
| `ue_fft` | 1.0 | 122.88 | Receive front end: cyclic-prefix removal, frequency-offset correction, FFT input, resource-element output. |
| `ue_refork` | 1.2 | 122.88 | Forks the FFT's resource elements: to the stages in the fabric and, filtered, to the software. |
| `ue_ifft` | 1.0 | 122.88 | Transmit front end: symbol store, IFFT input, cyclic prefix. |
| `ue_txs` | 1.1 | 122.88 | Plays transmit bursts of time samples at their time stamps. |
| `ue_rxpk` | 1.1 | 122.88 | Packs received samples for the software (used for the cell search). |
| `trx_ctrl` | 1.0 | 122.88 | Control lines of an external RF front end from the TDD tables. |

## Downlink control channel (PDCCH)
| Core | Version | Clock (MHz) | Task |
|---|---|---|---|
| `ue_cbtap` | 1.1 | 245.76 | Writes the CORESET symbols of the resource-element stream into the CORESET buffer. |
| `ue_pdcch_ctl` | 1.3 | 245.76 | Runs a slot's search spaces and candidates and writes the DCI records. |
| `ue_pdcch_cbrd` | 1.2 | 245.76 | Reads a CORESET symbol from the CORESET buffer. |
| `ue_pdcch_est` | 1.0 | 245.76 | Channel estimation, matched filter and LLRs of one CORESET symbol. |
| `ue_pdcch_cand` | 1.0 | 245.76 | One candidate's LLRs, de-interleaved, descrambled and rate-recovered. |
| `ue_polar_sc` | 1.0 | 245.76 | Successive-cancellation polar decoder. |
| `ue_polar_ctl` | 1.1 | 245.76 | Polar code parameters, information bits, CRC. |

## Downlink data channel (PDSCH), receiver
| Core | Version | Clock (MHz) | Task |
|---|---|---|---|
| `ue_rering` | 1.2 | 245.76 | Writes the resource elements into the ring of the last slots. |
| `ue_rarb` | 1.2 | 245.76 | Arbiter of the resource-element ring's read port. |
| `ue_pdisp` | 1.1 | 245.76 | Starts PDSCH jobs on the front end in order, within their deadline. |
| `ue_pdsch_rd` | 1.1 | 245.76 | Reads a job's resource elements from the resource-element ring. |
| `ue_chest` | 1.1 | 245.76 | PDSCH channel estimation from the DMRS. |
| `du_idft4096` | 1.2 | 245.76 | Bit-exact implementation of OAI's fixed-point inverse DFT (4096 / 2048 points) for the channel estimator: top. |
| `ue_pdsch_eq` | 1.1 | 245.76 | Channel level, matched filter, LLRs. |

## Downlink data channel (PDSCH), decoder
| Core | Version | Clock (MHz) | Task |
|---|---|---|---|
| `du_descr` | 1.0 | 245.76 | LLR input buffer and descrambling. |
| `ue_pdsch_dec_ctl` | 1.3 | 245.76 | Control of one TB (HARQ contexts, code blocks, SD-FEC words, records). |
| `du_deint` | 1.0 | 245.76 | Code-block split and de-interleaving of the LLRs. |
| `du_harq_comb` | 1.0 | 245.76 | HARQ soft combining and the circular buffers. |
| `du_sbuf_rd` (in `du_sbuf/`) | 1.0 | 245.76 | Reads soft bits from the DDR4. |
| `du_sbuf_wr` (in `du_sbuf/`) | 1.0 | 245.76 | Writes soft bits to the DDR4. |
| `du_ldpc_feed` | 1.0 | 245.76 | Input side of the hardened LDPC decoder (SD-FEC) and write-back of soft bits. |
| `ue_ldpc_out` | 1.3 | 245.76 | Output side of the SD-FEC, CB / TB CRC, payload. |
| `du_pl_wr` (in `du_sbuf/`) | 1.1 | 245.76 | Writes decoded payload to the DDR4. |
| `ue_pdsch_ind` | 1.1 | 245.76 | The records that go to the software. |

## Measurement
| Core | Version | Clock (MHz) | Task |
|---|---|---|---|
| `ue_meas` | 1.1 | 245.76 | CSI-RS and CSI-IM measurement sums. |

## Uplink
| Core | Version | Clock (MHz) | Task |
|---|---|---|---|
| `ue_ul_job` | 1.4 | 122.88 | Parses the uplink job of a slot and starts the uplink generators. |
| `dlsch_front` | 1.1 | 122.88 | PUSCH encoder front: TB CRC, code-block segmentation, input of the LDPC encoder. |
| `ue_ulsch_back` | 1.0 | 122.88 | PUSCH encoder back: rate matching and interleaving of the encoded code blocks. |
| `ul_fbuf` | 1.2 | 122.88 | Buffer of encoded PUSCH bits between the encoder and the mapper. |
| `ue_pusch_map` | 1.2 | 122.88 | PUSCH mapper: scrambling, modulation, DMRS, resource-element mapping. |
| `ue_pucch` | 1.0 | 122.88 | PUCCH formats 0, 1 and 2. |
| `ue_srs` | 1.1 | 122.88 | SRS generator. |
| `ue_prach` | 1.1 | 122.88 | PRACH generator (frequency domain). |
| `ue_ulcomp2p` | 1.3 | 122.88 | Composes the uplink symbols of a slot from PUSCH, PUCCH, SRS; late merge of the fabric's HARQ-ACK. |
| `ue_ultime2` | 1.5 | 122.88 | Time stamps of the uplink slots (timing advance, clock slips). |
| `ue_ulsrc` | 1.6 | 122.88 | Uplink source: sends the composed symbols to the IFFT at their time. |
| `ue_prtx` | 1.2 | 122.88 | PRACH transmitter: inverse DFT, cyclic prefix and slot timing. |
| `ue_ulst_mux` | 1.1 | 122.88 | Merges the uplink status streams. |

## Fabric-made HARQ-ACK and uplink data
| Core | Version | Clock (MHz) | Task |
|---|---|---|---|
| `ue_fack` | 0.6 | 122.88 | Puts the HARQ-ACK of a just-decoded PDSCH into the PUCCH at the last moment. |
| `ue_pucmux_d` (in `ue_pucmux/`) | 1.0 | 122.88 | Joins the PUCCH descriptors of the slot job and of ue_fack. |
| `ue_pucmux_r` (in `ue_pucmux/`) | 1.0 | 122.88 | Splits the PUCCH generator's output between the composer and ue_fack's side buffer. |
| `ue_ulstage` | 0.1 | 122.88 | Receives the uplink data that the software stages ahead of a grant. |
| `ue_ulgrant` | 0.4 | 122.88 | Turns an uplink grant (DCI) into a MAC PDU and a PUSCH job without software. |

## Messages to and from the software
| Core | Version | Clock (MHz) | Task |
|---|---|---|---|
| `ue_ringr` | 1.0 | 150 | Software -> fabric: reads frames from the shared-memory rings of the A53 and the R5. |
| `ue_rxp` | 1.3 | 122.88 | Parses the packets from the software (registers, jobs, samples, resource elements). |
| `ue_jobdmx` | 1.2 | 245.76 | Demultiplexes the software's job messages to the stages of the fabric. |
| `ue_recmux` | 1.4 | 245.76 | Merges all record streams into packets for the software, and the statistics. |
| `ue_txmux` | 1.2 | 122.88 | Multiplexes the packets to the software. |
| `ue_ringw` | 1.0 | 150 | Fabric -> software: writes frames into the shared-memory rings of the A53 and the R5. |
