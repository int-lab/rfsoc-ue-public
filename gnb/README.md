# The gNB side

The UE needs a gNB that schedules uplink data 2 slots after the grant (K2 = 2) and acknowledgements not earlier than 4 slots (K1 >= 4). OpenAirInterface (OAI) v3.0.0 has one setting for
both. The first patch adds a second one.

| File | What |
|---|---|
| `patches/0001-min-k1.patch` | **needed**: new setting `MACRLCs.min_k1` = smallest K1, apart from `min_rxtxtime` (which stays the smallest K2). 0 or absent = OAI's normal behaviour |
| `patches/0002-dl-blank-sec-slots.patch` | optional: new setting `MACRLCs.dl_blank_sec_slots` = N: no downlink data in the first N slots after each full second. Only for O-RAN radio units that stay silent there. Apply it after the first one |
| `gnb-du.n78.100mhz.k2_2.k1_4.example.conf` | example configuration of the DU. Addresses are placeholders. Lines marked `UE` are needed by the UE, lines marked `YOURS` depend on your set-up |
| `gnb-du.n78.40mhz.k2_2.k1_4.example.conf` | the same for a 40-MHz cell (centre 3699.99 MHz); it differs in five values: point A, the two carrier bandwidths, the two initial bandwidth parts. The radio unit must be set to 40 MHz and the same centre |

Only the DU is changed. The CU runs OAI's normal program and configuration.

## Build
```
git clone --branch v3.0.0 https://gitlab.eurecom.fr/oai/openairinterface5g.git
cd openairinterface5g
patch -p1 < <path>/gnb/patches/0001-min-k1.patch
cd cmake_targets
./build_oai -I      # once: the packages that OAI needs
./build_oai --gNB --ninja -t oran_fhlib_5g --cmake-opt -Dxran_LOCATION=<fronthaul library>   # for an O-RAN 7.2 radio unit
```
How to build the fronthaul library and how to set up the computer, clock and switch: OAI's document `doc/ORAN_FHI7.2_Tutorial.md`.

## Check
Start the DU with your configuration. Its log must contain `min_k1 4: K1 floor`. On the board, `sudo ue20 status` shows `smallest K2 seen: 2`.

## Licence
The patches and the configuration are derived from OpenAirInterface and stay under its licence, CSSL v1.0 (`../LICENSES/CSSL-1.0.txt`). The patches mark what was changed.
