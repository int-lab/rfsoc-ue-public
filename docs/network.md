# What the network must have

## The cell
The UE has been tested with these two cells:

| | |
|---|---|
| Standard | 5G standalone (SA) |
| Band, spacing | n78, TDD, 30 kHz |
| Bandwidth | **100 MHz** = 273 PRB, or **40 MHz** = 106 PRB |
| Carrier centre | 100 MHz: 3700.02 MHz (point A = ARFCN 643392); 40 MHz: 3699.99 MHz (point A = ARFCN 645394) |
| SSB | 3699.84 MHz (ARFCN 646656) |
| TDD pattern | DDDSU, 2.5 ms; special slot 6 downlink, 4 guard, 4 uplink symbols |
| Layers | one is enough; the cell may have more antennas |
| Uplink data after the grant (K2) | **2 slots** |
| Acknowledgement after the data (K1) | **4 slots or more** |

Other carriers, bandwidths, TDD patterns and bands are not tested. The search frequency is fixed in `/opt/ue20/run/profiles`.

## Why the gNB needs a patch
OAI has one setting, `min_rxtxtime`, for both K1 and K2. The UE needs 2 for K2 and 4 for K1. With K1 = 2 the UE program stops. The patch in [../gnb/](../gnb/) adds the setting `min_k1`.
Another gNB (not OAI) may work if it can be set to these values; nobody has tried.

| Setting in the DU's configuration | Value |
|---|---|
| `gNBs.min_rxtxtime` | 2 |
| `MACRLCs.min_k1` (with the patch) | 4 |
| `MACRLCs.min_grant_prb` | 10 |
| `MACRLCs.pusch_FailureThres` | 400 |

How to apply the patch, and a complete example: [../gnb/README.md](../gnb/README.md).

## The core
Tested with one 5G core. Any 5G core that works with OAI's gNB should do, for example Open5GS:
- a subscriber with the same IMSI, K and OPc as in the UE's settings (Milenage)
- the DNN and the slice (SST, SD) allowed for this subscriber
- data session type IPv4

## The radio
Tested over the air with a commercial O-RAN 7.2 radio unit, 2 transmit and 2 receive ports, in a shielded room. The UE received the cell at about -62 dBm (SS-RSRP), and the gNB
received the UE with about 17 dB signal-to-noise ratio. The gNB controls the UE's transmit power as usual.
