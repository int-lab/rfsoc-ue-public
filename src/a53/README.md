# Programs of the Cortex-A53

| Folder | Content |
|---|---|
| `oai/rfsoc-ue.patch` | our changes of 22 files of OAI v3.0.0 |
| `oai/new/` | three new files that go into OAI's tree |
| `glue/oai_side/` | the hook functions that OAI calls and everything that needs OAI's headers; copied into OAI's `executables/` |
| `glue/fabric/` | job compilers (OAI structures -> fabric jobs), records, deadlines, watchdogs, comparators; independent of OAI's threads |
| `glue/pusch/` | software side of F-PUSCH: staging of uplink data, tables of the grant core, the reference model |
| `radio_plugin/` | `librfsoc_ue.so`, OAI's radio device: samples, resource elements, jobs and records over the shared-memory rings |
| `r5_agent/` | the Linux program that gives the R5 its configuration and reads its records |
| `build/` | build scripts |

Build: `build/fetch_sysroot.sh`, `build/get_oai.sh`, `build/build_ue.sh`, see [../../docs/building.md](../../docs/building.md).

All functions of the glue are off unless the environment variables `UE_FAB`, `UE_RE`, ... are set. The released set is `deploy/ue20_pkg/run/ue.env`; their meaning is
explained at the top of `glue/oai_side/ue_fab.c` and of the header that implements each of them.

Changes inside OAI: calls of the hooks; a loop that measures the carrier frequency offset after the cell search; filters against single wrong timing and power measurements;
HARQ-ACK bookkeeping when a DCI was missed; no retune without a known cell; T310 only in connected mode; priority inheritance for the MAC / RLC / PDCP locks; a longer
transmit queue; help for the thread that delivers downlink packets. Each has its own switch in the environment or is marked in the code.
