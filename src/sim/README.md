# Tests on a PC

C simulation of 11 parts of the fabric with g++. No board, no AMD licence and no Vivado run; only the header files of Vitis HLS 2025.2 are needed (`HLS_INCLUDE`).

    ./run_tests.sh              # all, about one minute
    ./run_tests.sh ue_fack      # one

| Test | What is compared |
|---|---|
| `ue_time` | time base and 1PPS, against a counter model |
| `trx_ctrl` | control lines for several TDD patterns, 29 million clocks |
| `ue_rxpk` | packets of received samples |
| `ue_jobdmx` | distribution of job messages, with broken and late ones |
| `ue_polar` | polar decoder and CRC of the PDCCH, **against results of OAI** |
| `ue_fack` | late HARQ-ACK in the PUCCH, **against symbols of OAI**, 96 839 checks |
| `ul_fbuf` | buffer of coded uplink bits with late and missing data |
| `ue_ulstage` | intake of staged uplink data, against the reference model |
| `ue_ulgrant_plan` | packing plan of the MAC PDU, 1 million checks against the reference model |
| `ue_ringr` | ring from the software to the fabric, with the real software side |
| `ring_sw` | software side of the rings against a model of the fabric |

`model/` holds the reference models, `data/` the inputs. `data/polar_cases.bin` and `data/fack_vec.bin` were made with OAI v3.0.0's own functions and synthetic values.
The other cores were tested against OAI too, but those tests need OAI's simulators or AMD's C models and are not part of this repository.
