#!/usr/bin/env python3
"""ue_radiod - the radio daemon of the UE on the RFSoC 4x2 (PYNQ 4.0, as root).

It loads the bitstream, sets the clocks and the RF data converters, writes the fixed configuration of the fabric's cores and serves ONE client (the UE's
radio library librfsoc_ue.so) over TCP, port 50120, with a text protocol: one command per line, the reply is "OK ..." or "ERR ...", "HB" gets no reply.
Commands: HELLO, CONFIG, START, STOP, HB, FREQ, GAIN, STATS, U9STATE, U9STATS, REGR / REGW, MEMR / MEMW, FPTAB, FABSRC, VOP, BYE. It is not in the data path:
samples, jobs and records go between the fabric and the UE program through the DMA ring.

In order:
  1. refuses to start while another program owns the radio;
  2. clocks (LMK 245.76 MHz, LMX 491.52 MHz), bitstream, mixers for the start carrier, every core in its safe state;
  3. clock chip on the external 10 MHz (J14), mixers again, multi-tile synchronisation of the converters (oru_mts.py) and of their oscillators;
  4. allocates the DMA ring and writes the hand-over file /dev/shm/ue_ring.json for the UE program (ring_v20.py);
  5. writes the cores' registers (record paths, deadlines, ring addresses, F-ACK and F-PUSCH set-up) and checks them against the .hwh (u9_hwh.py);
  6. serves the client. A change of the carrier is a mixer change only, never a new synchronisation;
  7. watchdog: no line for 1 s after START, or a closed connection -> STOP, transmitter off;
  8. any error -> transmitter off; at exit, whatever the reason: transmitter off, stopped, test mode off.

Names in this file: "U4" = the radio cores (samples, FFT / IFFT, time base), "U9" = the channel-processing cores and the job / record paths, "F-ACK" = the fabric
makes the HARQ-ACK bit, "F-PUSCH" = the fabric makes the uplink data block for a grant.

--sim replaces the hardware by a fake (registers, converters, clocks) for tests on a PC; everything above the hardware layer is the same code.

    ue_radiod.py [--bit FILE.bit] [--config ue_radiod.json] [--bind 0.0.0.0] [--port 50120] [--carrier-mhz 3700.02] [--fe [--fe-inv 0]] [--allow-test-mode]
                 [--no-tx] [--int-ref] [--vop-ua N] [--rx-gain-max 110] [--log FILE] [--reg-trace FILE] [--stats-s 10] [--sim ...]"""
import argparse
import json
import logging
import os
import signal
import socket
import struct
import subprocess
import sys
import threading
import time

# =====================================================================================================================
# Address map and register map: THE single table to update when the integration changes. Base addresses: On the board
# the .hwh's ip_dict wins; a difference is logged. Offsets: 48 / 64-bit values are two 32-bit words, low word first. MAC
# / IP are big-endian integers (0x020a35000030, 0xC0A80A82), as in the HLS testbenches.
# =====================================================================================================================
BASE = {
    "axi_dma_cap": 0xA0000000, "gpio_eth": 0xA0010000, "gpio_mon": 0xA0020000, "gpio_mon2": 0xA0030000,
    "gpio_mrx": 0xA0040000, "gpio_mrx2": 0xA0050000, "gpio_mtx": 0xA0060000, "rf_clk_ctrl": 0xA0070000,
    "usp_rf_data_converter": 0xA0080000, "ue_time": 0xA0300000, "ue_rxp": 0xA0310000, "ue_txs": 0xA0320000,
    "ue_rxpk": 0xA0330000, "ue_txmux": 0xA0340000, "trx_ctrl": 0xA0360000,
    "ue_cap": None,          # capture gate + CAP_IQ packetiser: NOT built yet
}
REG = {
    "ue_time": dict(run=(0x10, 1), rate61=(0x18, 1), loop_r=(0x20, 1), tx_en=(0x28, 1), test_mode=(0x30, 1),
                    pps_latch=(0x38, 64), pps_n=(0x50, 32), pps_delta=(0x60, 32), cnt_now=(0x70, 64), cycles=(0x88, 32)),
    "ue_rxp": dict(board_mac=(0x10, 48), board_ip=(0x1c, 32), board_port=(0x24, 16), rx_frames=(0x2c, 32),
                   rx_tx_iq=(0x3c, 32), rx_bad_len=(0x4c, 32), rx_keepalive=(0x5c, 32), rx_arp=(0x6c, 32),
                   rx_other=(0x7c, 32), cycles=(0x8c, 32)),
    "ue_txs": dict(lead=(0x10, 16), lag=(0x18, 16), long_burst=(0x20, 32), tx_pkts=(0x28, 32), tx_samples=(0x38, 32),
                   tx_late_pkts=(0x48, 32), tx_late_samples=(0x58, 32), tx_late_gate=(0x68, 32),
                   tx_underflow_events=(0x78, 32), tx_underflow_samples=(0x88, 32), tx_order_err=(0x98, 32),
                   tx_overflow=(0xa8, 32), tx_too_early=(0xb8, 32), tx_disabled_drops=(0xc8, 32),
                   tx_long_burst=(0xd8, 32), gate_closed_no_end=(0xe8, 32), gate_rises=(0xf8, 32), fill=(0x108, 32),
                   cycles=(0x118, 32), rise_hist=(0x140, 32), fall_hist=(0x180, 32), first_hist=(0x1c0, 32)),
    "ue_rxpk": dict(board_mac=(0x10, 48), host_mac=(0x1c, 48), board_ip=(0x28, 32), host_ip=(0x30, 32),
                    board_port=(0x38, 16), host_port=(0x40, 16), stat_en=(0x48, 1), pattern=(0x50, 1),
                    rx_pkts=(0x58, 32), rx_drops=(0x68, 32), stat_pkts=(0x78, 32), rx_count=(0x88, 64), cycles=(0xa0, 32)),
    "ue_txmux": dict(board_mac=(0x10, 48), board_ip=(0x1c, 32), tx_rx_frames=(0x24, 32), tx_arp_frames=(0x34, 32),
                     tx_cap_frames=(0x44, 32), arp_replaced=(0x54, 32), cycles=(0x64, 32)),
    "trx_ctrl": dict(en=(0x10, 1), pin_cfg=(0x78, 30), state=(0x80, 32), frames=(0x90, 32), hp0=(0xe0, 32)),
    "ue_cap": {},            # register names unknown until the core exists
}
# ---- ue_rxp 1.1, ue_rxpk 1.1, ue_txmux 1.1, ue_fft, ue_ifft: offsets generated from the HLS drivers ----
from ue_u4_regs import REG_U4
for _c, _d in REG_U4.items():
    _d = dict(_d)
    if "loop_r" not in _d and "loop" in _d:
        _d["loop_r"] = _d["loop"]
    REG[_c] = _d
BASE.update({"ue_fft": 0xA0350000, "ue_ifft": 0xA0370000})
# ---- bases and offsets generated from the block design's address map + the build's HLS drivers. checked here, refused
# at import. ----
from ue_9a_regs import BASE_9A, REG_9A
# Their register map is taken from the .hwh at load (fp_install); a bitstream without ue_ulgrant changes nothing.
import fp_p10
import ring_v20                     # the DMA ring instead of the 10G MAC / PCS


# The daemon never uses axi_dma_cap (capture is refused) and reads gpio_mon / gpio_mon2 only when present.
OPTIONAL_U4 = ("axi_dma_cap", "gpio_mon", "gpio_mon2")


def _u4_table_diff():
    bad = []
    for _c, _d in REG.items():
        if not _d:
            continue
        for _n, _v in _d.items():
            if _n == "loop_r" and "loop_r" not in REG_9A.get(_c, {}):
                continue
            if REG_9A.get(_c, {}).get(_n) != _v:
                bad.append(f"{_c}.{_n}: U4 {_v} ue_9a {REG_9A.get(_c, {}).get(_n)}")
    for _c, _b in BASE.items():
        if _c in OPTIONAL_U4 and _c not in BASE_9A:
            continue
        if _b is not None and BASE_9A.get(_c, (None,))[0] != _b:
            bad.append(f"{_c}: base U4 {_b:#x} ue_9a {BASE_9A.get(_c, (None,))[0]}")
    return bad


_d = _u4_table_diff()
if _d:
    raise SystemExit("ue_9a register tables differ from U4's for U4 cores (wrong register files): %s" % _d)
U4_CORES = ("ue_time", "ue_rxp", "ue_txs", "ue_rxpk", "ue_txmux", "trx_ctrl", "ue_fft", "ue_ifft")
for _c, _d in REG_9A.items():
    if _c not in REG or not REG[_c]:
        REG[_c] = dict(_d)
    else:
        for _n, _v in _d.items():                 # only the APPENDED 1.2 registers are added
            REG[_c].setdefault(_n, _v)
for _c, (_b, _sz, _k) in BASE_9A.items():
    BASE.setdefault(_c, _b)
# the rest are mapped when present
U9_REQUIRED = ("ue_refork", "ue_jobdmx", "ue_recmux", "ue_ulsrc", "ue_prtx")
U9_CORES = tuple(sorted(c for c in REG_9A if c not in U4_CORES))
U9_MEMS = tuple(sorted(c for c, v in BASE_9A.items() if v[2] == "Mem0"))


def fp_install(hwh_path):
    """a .hwh with ue_ulgrant -> its cells' registers into REG / BASE / U9_CORES (F-PUSCH, fp_p10.detect); without it ->
    None and the tables stay as they are."""
    global U9_CORES
    import u9_hwh
    det = fp_p10.detect(u9_hwh.parse_hwh(hwh_path), fp_p10.hwh_cores(hwh_path))
    if det is None:
        return None
    for c, d in det["regs"].items():
        REG.setdefault(c, {}).update(d)
    for c, b in det["bases"].items():
        BASE[c] = b
    U9_CORES = tuple(sorted(set(U9_CORES) | set(det["bases"])))
    log.info("F-PUSCH cells in %s: %s; FPTAB %s, tab_gen (table word 1023, ue_ulgrant %s) %s%s", os.path.basename(hwh_path),
             sorted(det["regs"]), "possible" if det["tab"] else "NOT possible", det["version"], "used" if det["tab_gen"] else "not used",
             f" (missing {det['missing']})" if det["missing"] else "")
    return det
def ring_install(hwh_path):
    """a .hwh with ue_ringw + ue_ringr -> their registers into REG / BASE / U9_CORES (ring_v20.detect); returns the detect
    dict (has_xg / has_ring / ring_hz / tick_us) or None without a .hwh. Without the ring cores the tables stay
    exactly as before."""
    global U9_CORES
    det = ring_v20.detect(hwh_path)
    if det is None or not det["has_ring"]:
        return det
    for c, t in ring_v20.RING_REGS.items():
        REG[c] = dict(t)
        if c in det["bases"]:
            BASE[c] = det["bases"][c]
    U9_CORES = tuple(sorted(set(U9_CORES) | set(ring_v20.RING_REGS)))
    log.info("ring cells in %s: %s at %s, ring clock %s Hz (tick_us %d), 10G path %s", os.path.basename(hwh_path),
             det["versions"], {c: hex(b) for c, b in det["bases"].items()}, det["ring_hz"], det["tick_us"],
             "present" if det["has_xg"] else "absent")
    return det


# HLS cores built with "s_axilite port=return" have NO ap_start pin: ap_start is bit 0 of their AXI-Lite CTRL register
# (offset 0), 0 after every reset, so the core never runs until software writes it. ue_pucch and ue_pusch_map CTRL = 0x4
# (idle, never started): no PUCCH / PUSCH grid would ever leave them. Reads back 0x81 while running. Both sit on FAB_RST
# UL: kept (reg_keeper).
AP_CTRL_CORES = tuple(sorted(c for c in REG_9A if "ap_ctrl" in REG_9A[c]))      # ue_pucch, ue_pusch_map
AP_CTRL_RUN = 0x81
# SD-FEC (PG256) AXI-Lite registers the daemon uses. AXIS_ENABLE resets to 0x09 (CTRL + STATUS only): DIN / DOUT stay
# disabled until software writes 0x3F, so a decoder takes the CTRL word and then never the LLRs. The decoders reset with
# rst_d8 (rf_clk lock), the encoder with FAB_RST UL (rstgen rstn_ul): sdfec_keeper restores.
SDFEC_CELLS = ("sd_fec_dec0", "sd_fec_dec1", "sd_fec_enc")
SDFEC_REG = dict(active=0x08, axis_width=0x0C, axis_enable=0x10, order=0x18, isr=0x1C, ecc_isr=0x2C)
SDFEC_AXIS_ALL = 0x3F
REC_HOST_PORT = 50132        # fixed in the fabric; the board's source port is a register
REFORK_COUNTERS = ("host_pkts", "host_full", "host_mask", "ring_pkts", "ring_drop", "ticks", "grid_mis", "tick_drop")
FFT_COUNTERS = ("re_pkts", "re_drops", "fft_ovf", "win_syms", "win_skips", "fin_drops", "no_meta", "align_rej", "slip_late",
                "slips", "reg_writes", "grid", "lat_up", "lat_lo", "last_wseq", "nco_w", "cfg_ovr")
IFFT_COUNTERS = ("re_syms", "re_drop", "re_order_err", "re_bad", "ifft_ovf", "fin_drops", "iq_pkts", "iq_drop", "iq_bad",
                 "stalls", "nco_w", "lat", "cfg_ovr")    # cfg_ovr: the xfft word override in use
RE_TX_MIN_US = 250           # RE_UL symbol complete at the board this long before its ts (IFFT pipeline ~ 110 us + scheduler)
HIST_DEPTH = 16              # ue_txs rise_hist / fall_hist / first_hist [16]
TXS_COUNTERS = ("tx_pkts", "tx_samples", "tx_late_pkts", "tx_late_samples", "tx_late_gate", "tx_underflow_events",
                "tx_underflow_samples", "tx_order_err", "tx_overflow", "tx_too_early", "tx_disabled_drops",
                "tx_long_burst", "gate_closed_no_end", "gate_rises", "fill")

# the README's start-up list ("Daemon start-up: HLS AXI-Lite registers reset to 0, so before START the daemon must write
# ..."), in the order written here
STARTUP_ORDER = [("ue_rxp", "board_mac"), ("ue_rxp", "board_ip"), ("ue_rxp", "board_port"),
                 ("ue_rxpk", "board_mac"), ("ue_rxpk", "board_ip"), ("ue_rxpk", "board_port"),
                 ("ue_txmux", "board_mac"), ("ue_txmux", "board_ip"),
                 ("ue_rxpk", "host_mac"), ("ue_rxpk", "host_ip"), ("ue_rxpk", "host_port"),
                 ("ue_txs", "lead"), ("ue_txs", "lag"), ("ue_txs", "long_burst"), ("ue_rxpk", "stat_en")]

# radio constants
DAC_BLK = (2, 0)             # DAC A = tile 230 = IP tile 2 block 0 (s20_axis) = the UE's TX
ADC_BLK = (2, 1)             # ADC A = tile 226 block 1 (m22 / m23) = the UE's RX
MTS_DAC_BLOCKS = [(2, 0), (0, 0)]
MTS_ADC_BLOCKS = [(2, 1), (2, 0)]
FS_CONV_MHZ = 4915.2         # converter rate; Nyquist zone edge every 2457.6 MHz
RF_CLK_HZ = 122.88e6         # rf_clk: one tick per sample at 122.88 MS/s, two at 61.44
RATES = (61.44e6, 122.88e6)
DSA_MIN, DSA_MAX = 0, 27     # dB, 1 dB steps
VOP_MIN, VOP_MAX = 2250, 40500
GPIO_ETH_RESETS, GPIO_ETH_QSFP_RUN = 0x0F1F, 1 << 17
PIN_SRC_LOW, PIN_SRC_RAW_TX = 0, 5          # trx_ctrl sources
LONG_BURST_OFF = 0xFFFFFFFF  # ue_txs: 0 = default 2 slots, 0xFFFFFFFF = off (test mode only here)
CAP_MAX_S = 0.020            # capture window <= 20 ms

DEFAULT_CFG = {
    "board_mac": "02:0a:35:00:00:30", "board_ip": "192.0.2.130", "board_port": 50131,
    # the DMA ring (used only when the .hwh has ue_ringw / ue_ringr; board_mac / ip / port stay: ue_rxp checks them)
    "ring": dict(ring_v20.DEFAULTS),
    "host_mac": "02:00:00:00:00:01", "host_ip": "192.0.2.1", "host_port": 50130,
    # records go to host port 50132 (fixed in the fabric) from board port rec_src_port; the capture port moved to 50134
    "cap_port": 50134, "rec_src_port": 50133,
    "carrier_mhz": 3700.02,
    "lead_ns": 10000, "lag_ns": 500,
    "conv_delay_ticks": 35, "pin_delay_ticks": 3,   # L and P, provisional; lead -= L-P, lag += L-P
    "tx_sample_advance": {"61440000": 0, "122880000": 0},
    "dsa_db": 0, "vop_ua": None, "rx_gain_max": 110,
    "mts_dac_target": 480, "mts_adc_target": 360,
    # accept an odd ADC FIFO offset
    "mts_adc_odd_ok": True,
    # post-retune converter-flag check: "strict" = a set FIFO / datapath flag latches a fault (TX off); "warn" = logged
    # only. Strict until the board shows whether the flags stay clear in normal streaming.
    "retune_flag_check": "strict",
    "agent_unit": "",
    "busy_patterns": [],
    # The switches are NOT here: they are the host's REG_WRITE frames.
    "u9": {
        **fp_p10.DEFAULTS,           # F-PUSCH keys (used only with ue_ulgrant in the bitstream; fpusch_en 0 = off)
        "ms_div": 245760,            # ue_recmux: d8 clocks per ms (245.76 MHz); 0 (reset) fires STATS every 1000 clocks
        "ul_rec_words": 2,
        "pl_base": 0x40000000,       # ue_recmux: TB payload ring, low 32 bits of the DataMover address (PL DDR4 + 1 GB,
                                     # u9_dmcmd adds 0x10 in bits 39:32) = where du_pl_wr writes (base 0x1_0400_0000 x 16 B)
        "pl_ring": 0x200000,         # ue_recmux: ring size in bytes
        "ldpc_pl_base": 0,           # ue_ldpc_out: word offset added to pl_addr / 16 (0 = the ring start above)
        "wd_lim": 245760,            # ue_jobdmx: a lane whose stage takes no word for 1 ms is aborted (0 = at once)
        "sym_gap_margin": 64,        # ue_ulsrc: sym_gap = N + 64; used only in mode 1
        "pk_gap": 8,                 # ue_prtx: idle ticks between PRACH TX_IQ packets; mode 1 only
        "pdisp_en": 0,               # ue_pdisp: 0 = every PDSCH job dropped (counted) even with FAB_EN PDSCH on
        "init": [],                  # extra [core, register, value] writes after the above (B-check set-ups)
        "ul_p_max": (1 << 47) - 1,   # ue_ul_job: per-symbol power ceiling (gain^2 x N_RE x level units); counts clips
                                     # only, the REs are never changed. Max = no clip until P_RE_REF / P_CMAX are
                                     # calibrated
        # hold a UL symbol / the PRACH record in ue_ulsrc until its play stamp is this close (us; written in samples of
        # the rate by ul_hold_regs). ue_txs accepts a packet at most 131 072 samples (1.07 ms at 122.88 MS/s) early, OAI
        # posts ~2.3 ms.
        "ul_hold_us": 600,           # symbols: released when stamp - now <= 600 us (0.6 ms: chain + gate lead below, 1.07 ms above)
        "ul_hold_pr_us": 300,        # PRACH record: 300 us
        "d_ul_ticks": 135168,        # ue_ul_job.d_ul in rf_clk ticks at both rates (122.88 per us): the latest a UL job
                                     # may arrive before its air time; >= ul_hold_us + t_ul_prep (446 us worst) +
                                     # margin. 135168 = 1100 us
        "ul_hold_max_us": 5000,      # a stamp further ahead (stale: START / re-ALIGN / SLIP) is released at once; 0 = hold OFF
        # ue_fack - written at CONFIG, kept over FAB_RST UL; fack_en 0 = off (the reset state). An F-ACK session also
        # sets ul_hold_us 150, d_ul_ticks 79872.
        "fack_en": 0, "fack_bind_lead": 24576, "fack_d_uci": 1229, "fack_early_max": 8, "fack_res_sym": 12,
        "fack_w_max": 737280, "fack_t_adv": 4096,
        "tx_early_win_us": 0,        # ue_txs too-early window (fallback knob); 0 = the core's default 131 072 samples
        "rarb_tmo": 491520000        # ue_rarb: d8 clocks a request may WAIT for its symbols before the job is rejected
                                     # late (0 = never: if the RE stream stops, one missing symbol blocks client P for
                                     # good). 2 s: live, a bank reused 3 slots later already makes the verdict LATE, so
                                     # this only unblocks a stopped stream; the lockstep replays legitimately wait >=
                                     # their 0.5 s slot time-out for the next slot's REs
    },
}

log = logging.getLogger("ue_radiod")


def ul_cfg_regs(fs, u, tsa=0):
    """the uplink chain's register set for one sample rate. These registers are 0 after every reset and the cores sit on
    the uplink stage reset (FAB_RST UL), so the keeper restores them (reg_keeper). Units: the slot index counts
    rf_clk ticks (0..61439 per slot) at BOTH rates; sample-domain values (FFT length, cyclic prefix) follow the
    rate. The per-session numbers (timing advance, time stamps, gains) travel in the uplink job itself."""
    n = 2048 if fs == 61.44e6 else 4096
    cp = 9 * n // 128                          # normal CP at 30 kHz: 288 / 144 samples
    cp0 = cp + n // 64                         # first symbol of each half subframe: 352 / 176 (14 n + 13 cp + cp0 = slot)
    dul = int(u.get("d_ul_ticks", 135168))    # u9.d_ul_ticks (default 135168 = 1100 us)
    if not 12288 <= dul <= 1048575:
        raise ValueError(f"u9.d_ul_ticks {dul}: outside 12288 (100 us) .. 1048575 (20-bit register)")
    return [("ue_ul_job", "spslot", 61440), ("ue_ul_job", "d_ul", dul),   # rf_clk ticks per slot / D_ul
            ("ue_ul_job", "early_max", 10), ("ue_ul_job", "fft", n),
            ("ue_ul_job", "lvl", 0x808040),     # per-RE level by channel: PUSCH data 64, PUCCH 128, SRS 128
            ("ue_ul_job", "p_max", int(u["ul_p_max"])),
            ("ue_ultime2", "fft", n), ("ue_ultime2", "cp0", cp0), ("ue_ultime2", "cp", cp),
            ("ue_ultime2", "first_sym_samp", 0),   # sref is a slot start, not OAI's read position
            ("ue_ultime2", "rx2tx", 6),            # OAI's DURATION_RX_TO_TX (cancels in the stamp arithmetic)
            # first TX sample = T(m) - first_sym_samp - N_TA_offset - TA + tx_adv, T(m) = the ALIGNed grid's slot start;
            # The host REGWs the sum if cl_sample_advance != 0. there tsa must stay 0 (it is, until calibrated).
            ("ue_ultime2", "tx_adv", (-int(tsa)) & 0xFFFF),
            ("ue_ultime2", "reset", 0),            # 1 = TA state and counters cleared at every slot
            ("ue_pusch_map", "run", 0),            # ue_ul_job's D_ul check gates
            ("ue_pusch_map", "lead", 0),
            ("ue_pusch_map", "cfg_amp", 0x8000 | 512),            # UE mode + AMP 512
            ("ue_pusch_map", "dmrs_amp", (723 << 16) | 512),      # DMRS at CDM 2 / CDM 1
            ("ue_pusch_map", "pm_info", 0),        # no precoding (1 port)
            ("ue_srs", "fft", n), ("ue_pucch", "amp", 512), ("ue_prach", "amp", 512)] + \
           [(c, "ap_ctrl", AP_CTRL_RUN) for c in AP_CTRL_CORES]     # last: started after their configuration


def ul_hold_regs(fs, u):
    """In plain words: ue_txs drops a TX packet whose end is more than 131 072 samples (1.07 ms at 122.88 MS/s, 2.13 ms at
    61.44) ahead of its counter, and OAI posts UL jobs ~2.3 ms ahead, so ue_ulsrc holds each symbol (and the PRACH
    record) until its play stamp is at most H ahead: wait while H < stamp - now <= H_max. Values in SAMPLES of the
    rate (the counter ue_txs judges with). H_max 0 (or H >= H_max) = hold off (the cores' reset state). ue_ulsrc
    and ue_txs sit on the system reset (not on FAB_RST UL): written at bring-up / CONFIG, no keeper. A register the
    bitstream lacks is skipped by the caller."""
    sps = fs / 1e6
    win = int(u["tx_early_win_us"])
    return [("ue_ulsrc", "h_lead", round(int(u["ul_hold_us"]) * sps)), ("ue_ulsrc", "h_max", round(int(u["ul_hold_max_us"]) * sps)),
            ("ue_ulsrc", "h_pr", round(int(u["ul_hold_pr_us"]) * sps)), ("ue_txs", "early_win", round(win * sps) if win else 0)]


TXPATH_US = {61.44e6: 62.6, 122.88e6: 128.9}   # ulsrc release -> first ue_ifft packet at ue_txs (chain sim)


def hold_check(fs, u, lead_ns):
    """H must cover the TX path after the hold plus ue_txs's gate lead, else every symbol is late."""
    need = TXPATH_US[fs] + lead_ns / 1000.0 + 10.0
    if int(u["ul_hold_us"]) < need:
        raise ValueError(f"u9.ul_hold_us {u['ul_hold_us']} < {need:.1f} us (TX path {TXPATH_US[fs]} + gate lead + 10 us at "
                         f"{fs / 1e6:.2f} MS/s): every UL symbol would reach ue_txs late")


def fack_regs(fs, u, lead_ns=10000):
    """ue_fack's registers + ue_ulcomp2p.res_sym; en LAST. All on rstn_ul: kept."""
    en = int(u.get("fack_en", 0))
    bl, du, em, rs = int(u["fack_bind_lead"]), int(u["fack_d_uci"]), int(u["fack_early_max"]), int(u["fack_res_sym"])
    wm, ta = int(u["fack_w_max"]), int(u["fack_t_adv"])
    rng = dict(fack_en=(en, 0, 1), fack_bind_lead=(bl, 12288, 122880), fack_d_uci=(du, 0, (1 << 20) - 1),
               fack_early_max=(em, 1, 31), fack_res_sym=(rs, 12, 13), fack_w_max=(wm, 12288, (1 << 20) - 1),
               fack_t_adv=(ta, 0, (1 << 16) - 1))
    for k, (v, lo, hi) in rng.items():
        if not lo <= v <= hi:
            raise ValueError(f"u9.{k} {v}: outside {lo} .. {hi}")
    if en:
        hold = int(u["ul_hold_us"])
        dul = int(u.get("d_ul_ticks", 135168))
        if dul < round((446 + hold) * 122.88):
            raise ValueError(f"F-ACK: u9.d_ul_ticks {dul} < (446 us UL preparation + H {hold} us) x 122.88")
        need = round((TXPATH_US[fs] + lead_ns / 1000.0 + 34.0) * 122.88)   # TX path + gate lead + read-out 21 + pucch 3 + 10
        if bl < need:
            raise ValueError(f"F-ACK: u9.fack_bind_lead {bl} < {need} ticks (a symbol 13 bound at t_b must still pass the TX path)")
        if wm < bl:
            raise ValueError(f"F-ACK: u9.fack_w_max {wm} < fack_bind_lead {bl}")
    return [("ue_fack", "spslot", 61440), ("ue_fack", "bind_lead", bl), ("ue_fack", "d_uci", du),
            ("ue_fack", "early_max", em), ("ue_fack", "res_sym", rs), ("ue_fack", "epoch", 0), ("ue_fack", "w_max", wm),
            ("ue_fack", "t_adv", ta), ("ue_ulcomp2p", "res_sym", rs), ("ue_fack", "en", en)]


def rarb_guard_regs(fs):
    """ue_rarb's overwrite guards, in OFDM symbols (35.7 us each). g_m = 2; g_c = 2. PROVISIONAL: the two-pass front
    lengthens the P lease and the real hold is not measured. a non-zero late count (ue_rarb n_late_p) with normal
    job timing = g_p too big; a payload DIFF / unexplained board-only NACK = too small. ue_rarb sits on the system
    reset (rst_d8), not on a stage reset: written at bring-up / CONFIG, no keeper."""
    return [("ue_rarb", "g_p", 5 if fs == 61.44e6 else 10), ("ue_rarb", "g_m", 2), ("ue_rarb", "g_c", 2)]


class Fault(Exception):
    """A hardware or safety error: TX goes off and START is refused until the daemon restarts."""


class Refused(Exception):
    """A request the daemon will not carry out (validation); TX goes off if it was on, nothing is latched."""


def mac_int(s):
    return int(s.replace(":", "").replace("-", ""), 16)


def ip_int(s):
    return struct.unpack(">I", socket.inet_aton(s))[0]


def kv(line):
    """'CMD a=1 b=x' -> {'a': '1', 'b': 'x'}"""
    out = {}
    for tok in line.split()[1:]:
        if "=" in tok:
            k, v = tok.split("=", 1)
            out[k] = v
    return out


def nyquist_zone(mhz):
    return int(mhz // (FS_CONV_MHZ / 2)) + 1


def mixer_signs(zone):
    """(DAC sign, ADC sign): even zones DAC -carrier, ADC +carrier; odd zones the original signs."""
    return (-1.0, 1.0) if zone % 2 == 0 else (1.0, -1.0)


# =====================================================================================================================
# Hardware layer. RealHw = PYNQ 4.0 on the board; SimHw = fakes with the same interface.
# =====================================================================================================================
class Trace:
    """Register / converter event trace (JSON lines); always on in --sim, optional on the board."""

    def __init__(self, path):
        self.f = open(path, "w") if path else None
        self.lock = threading.Lock()

    def ev(self, kind, **kw):
        if not self.f:
            return
        with self.lock:
            self.f.write(json.dumps(dict(t=round(time.time(), 6), ev=kind, **kw)) + "\n")
            self.f.flush()


class HwBase:
    def __init__(self, trace):
        self.trace = trace
        self.has_xg, self.has_ring, self.ring_det = True, False, None    # set at load from the .hwh

    def wr(self, core, name, val):
        off, bits = REG[core][name]
        val = int(val) & ((1 << bits) - 1)
        self._w32(core, off, val & 0xFFFFFFFF)
        if bits > 32:
            self._w32(core, off + 4, val >> 32)
        self.trace.ev("w", core=core, reg=name, val=val)

    def rd(self, core, name, idx=None):
        off, bits = REG[core][name]
        if idx is not None:
            return self._r32(core, off + 4 * idx)
        v = self._r32(core, off)
        if bits > 32:
            v |= self._r32(core, off + 4) << 32
        return v


class RealHw(HwBase):
    """PYNQ 4.0: Overlay, MMIO, PYNQ's xrfdc, AxiGPIO"""
    sim = False

    def __init__(self, args, trace):
        super().__init__(trace)
        self.args = args
        here = os.path.dirname(os.path.abspath(__file__))
        if here not in sys.path:
            sys.path.insert(0, here)

    def load(self, bit):
        import xrfclk
        import xrfdc
        from pynq import Overlay, MMIO
        self.xrfdc = xrfdc
        xrfclk.set_ref_clks(lmk_freq=245.76, lmx_freq=491.52)
        self.trace.ev("clocks", lmk=245.76, lmx=491.52)
        self.ol = Overlay(bit)
        self.trace.ev("overlay", bit=bit)
        ipd = self.ol.ip_dict
        # PYNQ v4's runtime metadata parser lists axi_bram_ctrl cores ONLY in mem_dict (type BRAM), never in ip_dict:
        # looking in ip_dict alone left them unmapped on the board
        memd = getattr(self.ol, "mem_dict", {}) or {}
        _hwh = os.path.splitext(bit)[0] + ".hwh"
        self.fp_det = fp_install(_hwh) if os.path.exists(_hwh) else None
        self.ring_det = ring_install(_hwh) if os.path.exists(_hwh) else None
        self.has_xg = "gpio_eth" in ipd                                       # the 10G path's GPIO
        self.has_ring = bool(self.ring_det and self.ring_det["has_ring"])
        if not self.has_xg and not self.has_ring:
            raise Fault(f"{bit}: neither the 10G path (gpio_eth) nor the DMA ring (ue_ringw / ue_ringr): no data path")
        self.mmio = {}
        for core in ("ue_time", "ue_rxp", "ue_txs", "ue_rxpk", "ue_txmux", "trx_ctrl", "ue_fft", "ue_ifft", "ue_cap") + U9_CORES + U9_MEMS:
            src = ipd if core in ipd else memd if (core in U9_MEMS and core in memd) else None
            if src is not None:
                a = src[core]["phys_addr"]
                if BASE.get(core) is not None and a != BASE[core]:
                    log.warning("address of %s in the .hwh 0x%X differs from the table 0x%X: using the .hwh", core, a, BASE[core])
                self.mmio[core] = MMIO(a, BASE_9A[core][1] if core in BASE_9A else 0x10000)
            elif core in U9_REQUIRED or core in U4_CORES:
                raise Fault(f"core {core} not in the overlay: is {bit} really ue_9a.bit?")
            elif core != "ue_cap":
                log.warning("U9 core %s not in the overlay (not mapped; its registers are not used)", core)
        # the .hwh's register lists against the daemon's tables (a wrong offset would write the wrong register)
        hwh = os.path.splitext(bit)[0] + ".hwh"
        if os.path.exists(hwh):
            import u9_hwh
            probs, notes = u9_hwh.check(u9_hwh.parse_hwh(hwh), {c: BASE[c] for c in self.mmio if BASE.get(c) is not None},
                                        {c: REG[c] for c in self.mmio if REG.get(c)})
            for n in notes:
                log.info("hwh: %s", n)
            if probs:
                raise Fault(f"{hwh} does not match the register tables (wrong register files): {probs[:6]}")
            self.trace.ev("hwh_check", ok=1, cores=len(self.mmio))
            log.info("hwh check: %d cores, base addresses and register offsets as in the tables", len(self.mmio))
        else:
            raise Fault(f"{hwh} missing: copy the .hwh next to the .bit (the register check needs it)")
        self.gpio_ddr = getattr(self.ol, "gpio_ddr", None)
        self.fec = {c: MMIO(ipd[c]["phys_addr"], 0x1000) for c in SDFEC_CELLS if c in ipd}   # SD-FEC (not in REG)
        self.has_cap = "ue_cap" in ipd and bool(REG["ue_cap"])
        self.rf = self.ol.usp_rf_data_converter
        self.gpio_clk = self.ol.rf_clk_ctrl
        self.geth = self.ol.gpio_eth if self.has_xg else None
        self.gcnt = {n: getattr(self.ol, n) for n in ("gpio_mtx", "gpio_mrx", "gpio_mrx2")} if self.has_xg else {}
        # mac_counters() never read them, so they are mapped only when the overlay has them
        self.gcnt.update({n: getattr(self.ol, n) for n in ("gpio_mon", "gpio_mon2") if n in ipd})
        self.EV = dict(IMM=xrfdc.EVNT_SRC_IMMEDIATE, TILE=xrfdc.EVNT_SRC_TILE, MIXER=xrfdc.EVENT_MIXER)
        self.MIX = dict(C2R=xrfdc.MIXER_MODE_C2R, R2C=xrfdc.MIXER_MODE_R2C, FINE=xrfdc.MIXER_TYPE_FINE,
                        BYPASS=xrfdc.COARSE_MIX_BYPASS, SCALE1=xrfdc.MIXER_SCALE_1P0)

    def _w32(self, core, off, v):
        self.mmio[core].write(off, v)

    def fec_rd(self, cell, name):
        return int(self.fec[cell].read(SDFEC_REG[name]))

    def fec_wr(self, cell, name, v):
        self.fec[cell].write(SDFEC_REG[name], int(v))
        self.trace.ev("w", core=cell, reg=name, val=int(v))

    def _r32(self, core, off):
        return self.mmio[core].read(off)

    def gpio_clk_write(self, val, mask):
        self.gpio_clk.channel1.write(val, mask)

    def gpio_clk_locked(self):
        return bool(self.gpio_clk.channel2.read() & 1)

    def geth_write(self, v):
        if self.geth is None:                        # no 10G path (never called then: eth_up is skipped)
            raise Fault("gpio_eth write on a bitstream without the 10G path")
        self.geth.channel1.write(v, 0xFFFFF)

    def geth_status(self):
        return self.geth.channel2.read() if self.geth is not None else 0

    def mac_counters(self):
        if not self.has_xg:                          # ring counters replace them (Radio.counters)
            return {}
        g = self.gcnt
        return dict(mac_tx_frames=g["gpio_mtx"].channel1.read(), mac_tx_underruns=g["gpio_mtx"].channel2.read(),
                    mac_rx_frames=g["gpio_mrx"].channel1.read(), mac_rx_fcs_err=g["gpio_mrx"].channel2.read(),
                    mac_rx_code_err=g["gpio_mrx2"].channel1.read(), mac_rx_overflows=g["gpio_mrx2"].channel2.read())

    def ddr_status(self):
        """PL DDR4 (TB payload ring) calibration, gpio_ddr channel 1: b0 calib_done, b1 ui reset (u9_ddr_stat)"""
        if self.gpio_ddr is None:
            return None
        v = self.gpio_ddr.channel1.read()
        return dict(calib=v & 1, ui_rst=v >> 1 & 1)

    def lmk(self):
        import lmk
        return lmk.LMK()

    def mts(self, cfg):
        import oru_mts
        return oru_mts.Mts(self.rf, dac_target=cfg["mts_dac_target"], adc_target=cfg["mts_adc_target"],
                           dac_dtc=oru_mts.Mts.O13D_DAC_DTC, adc_dtc=oru_mts.Mts.O13D_ADC_DTC, log=lambda *a: None)

    def rf_flags(self, clear=True):
        """RFDC interrupt status of the two blocks in use (FIFO over/underflow bits 0-3 and 28-29, datapath overflow), cleared
        after reading"""
        X = self.xrfdc
        out = {}
        for name, typ, (t, b) in (("DAC", 1, DAC_BLK), ("ADC", 0, ADC_BLK)):
            v = X._ffi.new("u32 *")
            X._lib.XRFdc_GetIntrStatus(self.rf._instance, typ, t, b, v)
            out[f"{name}{t}.{b}"] = int(v[0])
            if clear:
                X._lib.XRFdc_IntrClr(self.rf._instance, typ, t, b, 0xFFFFFFFF)
        return out

    def capture(self, *a, **k):
        raise Refused("capture not in this bitstream")


# ------------------------------------------------------------------ fakes for --sim
class _FakeBlock:
    def __init__(self, hw, name, adc):
        self.hw, self.name, self.adc = hw, name, adc
        self._mix = dict(CoarseMixFreq=0x10, EventSource=0, FineMixerScale=1, Freq=0.0, MixerMode=0, MixerType=2,
                         PhaseOffset=0.0)
        self._nz = 1
        self._dsa = dict(DisableRTS=0, Attenuation=0.0)
        self._vop = 20000

    def _log(self, what, **kw):
        self.hw.rf_calls.append((time.time(), f"{self.name}.{what}"))
        self.hw.trace.ev("rfdc", call=f"{self.name}.{what}", **kw)

    @property
    def MixerSettings(self):
        return dict(self._mix)

    @MixerSettings.setter
    def MixerSettings(self, v):
        self.hw._maybe_fail("mixer")
        self._mix = dict(v)
        self._log("MixerSettings", freq=v["Freq"], src=v["EventSource"])

    @property
    def NyquistZone(self):
        return self._nz

    @NyquistZone.setter
    def NyquistZone(self, v):
        self._nz = v
        self._log("NyquistZone", val=v)

    def UpdateEvent(self, ev):
        self._log("UpdateEvent", val=ev)

    def ResetNCOPhase(self):
        self._log("ResetNCOPhase")

    @property
    def DSA(self):
        return dict(self._dsa)

    @DSA.setter
    def DSA(self, v):
        self.hw._maybe_fail("dsa")
        self._dsa = dict(v)
        self._log("DSA", att=v["Attenuation"])

    def SetDACVOP(self, ua):
        self.hw._maybe_fail("vop")
        self._vop = int(ua)
        self._log("SetDACVOP", ua=int(ua))

    @property
    def OutputCurr(self):
        return self._vop


class _FakeTile:
    def __init__(self, hw, name, adc):
        self.hw, self.name = hw, name
        self.blocks = [_FakeBlock(hw, f"{name}.{b}", adc) for b in range(4)]

    def SetupFIFO(self, en):
        self.hw.rf_calls.append((time.time(), f"{self.name}.SetupFIFO"))
        self.hw.trace.ev("rfdc", call=f"{self.name}.SetupFIFO", val=int(en))


class _FakeRfdc:
    def __init__(self, hw):
        self.dac_tiles = [_FakeTile(hw, f"DAC{t}", False) for t in range(4)]
        self.adc_tiles = [_FakeTile(hw, f"ADC{t}", True) for t in range(4)]


def mts_verdict(r, cfg):
    """Refuse: a status bit; any tile not at its target latency; an odd offset on a DAC tile. An odd offset on an ADC tile
    is accepted (I and Q in separate FIFOs, the same delay in each; target reached) unless cfg mts_adc_odd_ok is
    false (the old rule)."""
    if r["dac_status"] != 0 or r["adc_status"] != 0:
        return False, f"multi-tile sync failed: DAC {r['dac']} ADC {r['adc']}", []
    tgt = {"DAC": int(cfg["mts_dac_target"]), "ADC": int(cfg["mts_adc_target"])}
    off_target = {k: v["latency"] for k, v in r["tiles"].items() if v["latency"] != tgt[k[:3]]}
    if off_target:
        return False, f"MTS latency not at its target ({tgt}): {off_target}", []
    odd = [k for k, v in r["tiles"].items() if v["offset"] % 2]
    odd_dac = [k for k in odd if k.startswith("DAC")]
    odd_adc = [k for k in odd if k.startswith("ADC")]
    if odd_dac or (odd_adc and not cfg.get("mts_adc_odd_ok", True)):
        return False, f"odd MTS FIFO offset (I/Q swap = mirrored spectrum): {odd_dac + (odd_adc if not cfg.get('mts_adc_odd_ok', True) else [])}", []
    notes = [f"odd ADC FIFO offset accepted (I / Q in separate FIFOs, latency at target): {odd_adc}"] if odd_adc else []
    return True, "", notes


class _FakeMts:
    def __init__(self, hw, cfg):
        self.hw, self.cfg = hw, cfg

    def sync(self):
        self.hw._maybe_fail("mts")
        self.hw.trace.ev("mts_sync")
        t = dict(DAC0=dict(latency=self.cfg["mts_dac_target"], offset=2), DAC2=dict(latency=self.cfg["mts_dac_target"], offset=2),
                 ADC2=dict(latency=self.cfg["mts_adc_target"], offset=int(self.cfg.get("sim_mts_adc_offset", 2))))
        return dict(dac_status=0, adc_status=0, dac="OK", adc="OK", tiles=t, odd_offsets=[k for k, v in t.items() if v["offset"] % 2])

    def sync_nco(self, dac_blocks, adc_blocks=()):
        self.hw.trace.ev("mts_sync_nco", dac=dac_blocks, adc=list(adc_blocks))
        for t, b in dac_blocks:
            blk = self.hw.rf.dac_tiles[t].blocks[b]
            ms = blk.MixerSettings
            ms["EventSource"] = 3
            blk.MixerSettings = ms
            blk.ResetNCOPhase()
        for t, b in adc_blocks:
            blk = self.hw.rf.adc_tiles[t].blocks[b]
            ms = blk.MixerSettings
            ms["EventSource"] = 3
            blk.MixerSettings = ms
            blk.ResetNCOPhase()

    def report(self):
        return self.sync()["tiles"]


class _FakeLmk:
    def __init__(self, hw):
        self.hw = hw

    def select(self, external):
        self.hw.trace.ev("lmk_select", external=bool(external))

    def wait_pll1(self, timeout=15.0):
        return dict(pll1_locked=1, input="external CLKin0 (J14) [sim]", seconds=0.0)


class SimHw(HwBase):
    """--sim: registers in a dict, fake converters / MTS / LMK / GPIO."""
    sim = True

    def __init__(self, args, trace):
        super().__init__(trace)
        self.args = args
        self.regs = {}
        self.rf_calls = []
        self.t_run = None
        self.fs = 122.88e6
        self.cycles = 0
        self.eth_ctl = 0
        self.emu = None
        self.emu_lock = threading.Lock()
        self.has_cap = True
        self.cap_buf = None
        self.fail_armed = False
        # ue_refork's state after a load / START (RE_HOST_EN 1, RING_EN 0, SSB_ONLY 0, mask all ones)
        self.regs[("ue_refork", REG["ue_refork"]["state"][0])] = 1 << 19
        self.regs[("ue_refork", REG["ue_refork"]["hmask_o"][0])] = 0xFFFFFFFF
        self.regs[("ue_refork", REG["ue_refork"]["hmask_o"][0] + 4)] = 0xFF
        self.ddr = dict(calib=1, ui_rst=0)
        self.fec = {c: {n: (0x09 if n == "axis_enable" else 0) for n in SDFEC_REG} for c in SDFEC_CELLS}   # reset values

    def fec_rd(self, cell, name):
        return self.fec[cell][name]

    def fec_wr(self, cell, name, v):
        self.fec[cell][name] = int(v)
        self.trace.ev("w", core=cell, reg=name, val=int(v))

    def ddr_status(self):
        return dict(self.ddr)

    def _maybe_fail(self, op):
        """--sim-fail OP: 'mts' fails at bring-up; every other OP only after bring-up (the client's commands)."""
        if self.args.sim_fail == op and (self.fail_armed or op == "mts"):
            raise RuntimeError(f"simulated failure of {op} (--sim-fail {op})")

    def load(self, bit):
        self.trace.ev("clocks", lmk=245.76, lmx=491.52)
        self.trace.ev("overlay", bit=bit, sim=True)
        # --sim-hwh names the bitstream the simulation stands for (F-PUSCH cells when it has ue_ulgrant); none = as
        # before (or $UE_RADIOD_SIM_HWH: how REG_GATE's daemon_sim, which builds its own args, gets the F-PUSCH cells;
        # --sim only)
        _sh = getattr(self.args, "sim_hwh", None) or os.environ.get("UE_RADIOD_SIM_HWH")
        self.fp_det = fp_install(_sh) if _sh else None
        self.ring_det = ring_install(_sh) if _sh else None
        if self.ring_det:
            self.has_xg, self.has_ring = self.ring_det["has_xg"], self.ring_det["has_ring"]
        self.rf = _FakeRfdc(self)
        self.EV = dict(IMM=0, TILE=2, MIXER=1)
        self.MIX = dict(C2R=2, R2C=3, FINE=2, BYPASS=0x10, SCALE1=1)
        if self.args.sim_emu_ctl:
            h, p = self.args.sim_emu_ctl.rsplit(":", 1)
            self.emu = socket.create_connection((h, int(p)), timeout=2.0)
            self.emu.settimeout(2.0)
            self._emu_cmd("HELLO wire=1 bit=ue_u3_sim")
            threading.Thread(target=self._emu_hb, daemon=True, name="sim_emu_hb").start()
            log.info("sim: data plane = ue_board_emu control port %s", self.args.sim_emu_ctl)

    def _emu_cmd(self, cmd):
        if not self.emu:
            return None
        with self.emu_lock:
            self.emu.sendall((cmd + "\n").encode())
            if cmd == "HB":
                return None
            rep = b""
            while not rep.endswith(b"\n"):
                c = self.emu.recv(1)
                if not c:
                    raise RuntimeError("emulator control link closed")
                rep += c
        r = rep.decode().strip()
        self.trace.ev("emu", cmd=cmd, rep=r)
        return r

    def _emu_hb(self):
        while self.emu:
            try:
                self._emu_cmd("HB")
            except OSError:
                return
            time.sleep(0.1)

    def _w32(self, core, off, v):
        old = self.regs.get((core, off), 0)
        self.regs[(core, off)] = v
        if core == "ue_time" and off == REG["ue_time"]["run"][0]:
            if v and not old:
                self.t_run = time.time()
                st = REG["ue_refork"]["state"][0]
                self.regs[("ue_refork", st)] = (self.regs.get(("ue_refork", st), 0) & ~(7 << 19)) | (1 << 19)   # START resets STREAM2
                self.fs = 61.44e6 if self.regs.get(("ue_time", REG["ue_time"]["rate61"][0]), 0) else 122.88e6
                self._emu_cmd("START")
            elif old and not v:
                self.t_run = None
                self._emu_cmd("STOP")
        if core == "ue_time" and off == REG["ue_time"]["tx_en"][0] and self.emu and self.t_run is not None:
            self._emu_cmd(f"CONFIG rate={self.fs:.0f} tx_enable={int(bool(v))}")

    def _r32(self, core, off):
        if off == REG.get(core, {}).get("cycles", (None,))[0]:      # BRAM table segments have no REG entry
            self.cycles = (self.cycles + 12288) & 0xFFFFFFFF
            return self.cycles
        if core == "ue_time" and off in (0x70, 0x74):
            c = int((time.time() - self.t_run) * self.fs) if self.t_run else 0
            return (c & 0xFFFFFFFF) if off == 0x70 else (c >> 32)
        return self.regs.get((core, off), 0)

    def gpio_clk_write(self, val, mask):
        self.trace.ev("gpio_clk", val=val)

    def gpio_clk_locked(self):
        return True

    def geth_write(self, v):
        self.eth_ctl = v
        self.trace.ev("gpio_eth", val=v)

    def geth_status(self):
        return 0x0303          # both channels: block_lock + rx_status, no resets; QSFP present (bit 16 low)

    def mac_counters(self):
        if not self.has_xg:
            return {}
        return dict(mac_tx_frames=0, mac_tx_underruns=0, mac_rx_frames=0, mac_rx_fcs_err=0, mac_rx_code_err=0,
                    mac_rx_overflows=0)

    def lmk(self):
        return _FakeLmk(self)

    def mts(self, cfg):
        return _FakeMts(self, cfg)

    def rf_flags(self, clear=True):
        if self.args.sim_fail == "fifo" and self.fail_armed:
            return {"DAC2.0": 0x1, "ADC2.1": 0}
        return {"DAC2.0": 0, "ADC2.1": 0}

    def capture(self, t0, n, fs):
        self._maybe_fail("cap")
        self.cap_buf = (t0, n)
        self.trace.ev("cap_arm", t0=t0, n=n)

    def cap_samples(self, off, n):
        t0, _ = self.cap_buf
        return [((t0 + off + k) & 0xFFFFFFFF) for k in range(n)]


# =====================================================================================================================
# The radio: bring-up, register writes, retune, gain, counters, safe state.
# =====================================================================================================================
class Radio:
    REG, Fault, Refused, log = REG, Fault, Refused, log      # for fp_p10 (r.REG, r.Fault, ...)

    def __init__(self, hw, cfg, args):
        self.hw, self.cfg, self.args = hw, cfg, args
        self.lock = threading.RLock()       # one hardware user at a time (client handler, watchdog, stats)
        self.streaming = False
        self.tx_on = False
        self.fault = None                   # latched Fault reason
        self.fs = 61.44e6
        self.carrier = {"rx": cfg["carrier_mhz"], "tx": cfg["carrier_mhz"]}
        self.zone = nyquist_zone(cfg["carrier_mhz"])
        self.mts_done = False
        self.mts_base = None
        self.mts_off = None
        self.dsa = None
        self.vop = None
        self.re = {}
        self.test_mode = 0
        self.loop = 0
        self.tx_enable_cfg = 1
        self.net = dict(board_mac=cfg["board_mac"], board_ip=cfg["board_ip"], board_port=int(cfg["board_port"]),
                        host_mac=cfg["host_mac"], host_ip=cfg["host_ip"], host_port=int(cfg["host_port"]),
                        cap_port=int(cfg["cap_port"]))
        self.gate = dict(lead_ns=cfg["lead_ns"], lag_ns=cfg["lag_ns"], long_burst=0)
        self.cap = dict(id=0, state="idle")
        self.retunes = 0
        self.rf_clk_ok = False             # no AXI access to the rf_clk cores before rf_clk runs
        self.u9_srst = 0                   # ue_jobdmx srst_seq (a change re-arms its state machines)
        self.fab_src = dict(ul=0, prach=0)
        self.u9_start_state = None
        self.net["rec_src_port"] = int(cfg.get("rec_src_port", 50133))
        self.lmk_ext = False               # LMK switched to CLK IN (J14) by this run
        self.fp = None                     # fp_p10.FpState when the bitstream has ue_ulgrant (F-PUSCH)
        self.ring = None

    # ---------------- bring-up ----------------
    def bring_up(self):
        a, c, hw = self.args, self.cfg, self.hw
        log.info("bring-up: %s (%s)", a.bit, "SIM" if hw.sim else "board")
        hw.load(a.bit)
        if getattr(hw, "fp_det", None):
            self.fp = fp_p10.FpState(hw.fp_det)
        self.setup_converters_initial("before rf_clk")
        self.rf_clock_up()
        self.write_u9_regs("after rf_clk lock")      # at once (ms_div 0 = STATS every 4 us; records to MAC 0)
        self.safe_state("bring-up")
        if not a.int_ref:
            L = hw.lmk()
            self.lmk_ext = True                                   # from here on, exit puts the LMK back
            L.select(True)
            s = L.wait_pll1(15.0)
            hw.trace.ev("lmk_ext", locked=int(s.get("pll1_locked", 0)))
            log.info("LMK on CLK IN (J14, GPSDO 10 MHz): %s", {k: s.get(k) for k in ("pll1_locked", "input", "seconds")})
            if not s.get("pll1_locked"):
                raise Fault("LMK PLL1 did not lock on CLK IN (J14): GPSDO 10 MHz connected and warm? (--int-ref for the board's own 10 MHz)")
            if not hw.sim:
                time.sleep(5.0)                                   # before the sync
            self.setup_converters_initial("after the clock change")   # mixers again after the LMK switch
        self.run_mts()
        if hw.has_xg:
            self.eth_up()
        if hw.has_ring:                              # halt, clear, allocate (CMA), program, ue_ringr ring A on, hand-
                                                     # over file
            self.ring = ring_v20.RingDaemon(self, hw.ring_det, self.cfg.get("ring"))
            try:
                self.ring.setup("bring-up")
            except (RuntimeError, ValueError) as e:
                raise Fault(f"ring set-up: {e}")
        self.write_startup_regs()
        self.write_pins()
        if c.get("vop_ua"):
            self.set_vop(int(c["vop_ua"]))
        self.set_dsa(int(c.get("dsa_db", 0)))
        hw.fail_armed = True
        log.info("bring-up done: carrier %.6f MHz zone %d, MTS %s off %s, pins %s, test mode %s",
                 self.carrier["rx"], self.zone, self.mts_base, "/".join(str(v) for v in (self.mts_off or {}).values()), "FE (source 5 on PmodA pin 1)" if a.fe else "all source 0",
                 "allowed" if a.allow_test_mode else "refused")

    def setup_converters_initial(self, why):
        """Full converter set-up (NyquistZone, mixers, SetupFIFO). ONLY before the multi-tile sync: after it this would re-run
        the FIFO set-up, so it refuses."""
        if self.mts_done:
            raise Fault("internal: full converter set-up requested after MTS")
        hw, X, M = self.hw, self.hw.EV, self.hw.MIX
        mhz = self.cfg["carrier_mhz"]
        self.zone = nyquist_zone(mhz)
        ds, as_ = mixer_signs(self.zone)
        for t, b in MTS_DAC_BLOCKS:
            blk = hw.rf.dac_tiles[t].blocks[b]
            blk.NyquistZone = self.zone
            blk.MixerSettings = {'CoarseMixFreq': M["BYPASS"], 'EventSource': X["IMM"], 'FineMixerScale': M["SCALE1"],
                                 'Freq': ds * mhz, 'MixerMode': M["C2R"], 'MixerType': M["FINE"], 'PhaseOffset': 0.0}
            blk.UpdateEvent(X["MIXER"])
        for t, b in MTS_ADC_BLOCKS:
            blk = hw.rf.adc_tiles[t].blocks[b]
            blk.NyquistZone = self.zone
            blk.MixerSettings = {'CoarseMixFreq': M["BYPASS"], 'EventSource': X["TILE"], 'FineMixerScale': M["SCALE1"],
                                 'Freq': as_ * mhz, 'MixerMode': M["R2C"], 'MixerType': M["FINE"], 'PhaseOffset': 0.0}
            blk.UpdateEvent(X["MIXER"])
        for t in sorted({t for t, _ in MTS_DAC_BLOCKS}):
            hw.rf.dac_tiles[t].SetupFIFO(True)
        hw.rf.adc_tiles[ADC_BLK[0]].SetupFIFO(True)
        self.carrier = {"rx": mhz, "tx": mhz}
        hw.trace.ev("converters_setup", why=why, mhz=mhz, zone=self.zone)
        log.info("converters set up (%s): %.6f MHz, zone %d, DAC %+g / ADC %+g", why, mhz, self.zone, ds, as_)

    def rf_clock_up(self, timeout=2.0):
        """rf_clk MMCM reset release and lock, then the HLS cores must count. No AXI access to the rf_clk cores before this
        (an access without rf_clk hangs the bus)."""
        hw = self.hw
        hw.gpio_clk_write(0, 0x1)
        time.sleep(0.01)
        hw.gpio_clk_write(1, 0x1)
        t0 = time.time()
        while not hw.gpio_clk_locked():
            if time.time() - t0 > timeout:
                raise Fault("rf_clk MMCM did not lock")
            time.sleep(0.001)
        time.sleep(0.01)
        c0 = hw.rd("ue_time", "cycles")
        time.sleep(0.01)
        if hw.rd("ue_time", "cycles") == c0:
            raise Fault("HLS cores not running after rf_clk lock")
        self.rf_clk_ok = True
        hw.trace.ev("rf_clk_locked")
        log.info("rf_clk locked, HLS cores running")

    def run_mts(self):
        """the multi-tile sync and its verdict, mts_verdict(): every tile must report its target latency; odd FIFO offsets are
        refused on the DAC tiles only. The ADC's I and Q leave in separate streams and get the same delay, so an
        odd ADC offset is harmless."""
        m = self.hw.mts(self.cfg)
        r = m.sync()
        tiles = r["tiles"]
        log.info("MTS: DAC %s ADC %s tiles %s", r["dac"], r["adc"], {k: (v["latency"], v["offset"]) for k, v in tiles.items()})
        log.info("MTS detail: %s", {k: {f: v[f] for f in ("dtc_t1", "dtc_pll", "windows_t1") if f in v} for k, v in tiles.items()})
        ok, why, notes = mts_verdict(r, self.cfg)
        for n in notes:
            log.info("MTS: %s", n)
        if not ok:
            raise Fault(why)
        m.sync_nco(MTS_DAC_BLOCKS, MTS_ADC_BLOCKS)
        self.mts = m
        self.mts_base = {k: v["latency"] for k, v in tiles.items()}
        self.mts_off = {k: v["offset"] for k, v in tiles.items()}
        self.mts_done = True
        self.hw.rf_flags(clear=True)
        self.hw.trace.ev("mts_done", latencies=self.mts_base, offsets=self.mts_off)

    def eth_up(self, timeout=3.0):
        """10G link up twice."""
        st = None
        for k in (1, 2):
            base = GPIO_ETH_QSFP_RUN
            self.hw.geth_write(base | GPIO_ETH_RESETS)
            time.sleep(0.2 if not self.hw.sim else 0)
            self.hw.geth_write(base | (GPIO_ETH_RESETS & ~1))
            time.sleep(0.5 if not self.hw.sim else 0)
            self.hw.geth_write(base)
            t0 = time.time()
            while time.time() - t0 < timeout:
                st = self.link_status()
                if st["rx_block_lock"] and st["rx_status"] and not st["rx_user_reset"]:
                    break
                time.sleep(0.05)
            log.info("10G link-up %d/2: %s", k, st)
            if k == 1 and not self.hw.sim:
                time.sleep(1.0)
        if not (st["rx_block_lock"] and st["rx_status"]):
            log.warning("10G receive channel not locked (cable / switch port / partner?): RX stream would go nowhere")
        return st

    def link_status(self):
        v = self.hw.geth_status()
        rx = (v >> 8) & 0xFF
        return dict(rx_block_lock=rx & 1, rx_status=rx >> 1 & 1, rx_hi_ber=rx >> 2 & 1, rx_user_reset=rx >> 7 & 1,
                    tx_block_lock=v & 1, qsfp_present=int(not (v >> 16 & 1)))

    def gate_ticks(self):
        """lead / lag in rf_clk ticks incl. the converter / pin difference (ue_txs header: lead - (L - P), lag + (L - P))."""
        lmp = int(self.cfg["conv_delay_ticks"]) - int(self.cfg["pin_delay_ticks"])
        lead = round(self.gate["lead_ns"] * 1e-9 * RF_CLK_HZ) - lmp
        lag = round(self.gate["lag_ns"] * 1e-9 * RF_CLK_HZ) + lmp
        if not (0 <= lead < 65536 and 0 <= lag < 65536):
            raise Refused(f"gate lead / lag out of range: lead {lead} lag {lag} ticks")
        return lead, lag

    def write_startup_regs(self):
        """The README's list, in STARTUP_ORDER; only while stopped (rate and addresses are latched at START)."""
        assert not self.streaming
        n, hw = self.net, self.hw
        lead, lag = self.gate_ticks()
        vals = {("ue_rxp", "board_mac"): mac_int(n["board_mac"]), ("ue_rxp", "board_ip"): ip_int(n["board_ip"]),
                ("ue_rxp", "board_port"): n["board_port"],
                ("ue_rxpk", "board_mac"): mac_int(n["board_mac"]), ("ue_rxpk", "board_ip"): ip_int(n["board_ip"]),
                ("ue_rxpk", "board_port"): n["board_port"],
                ("ue_txmux", "board_mac"): mac_int(n["board_mac"]), ("ue_txmux", "board_ip"): ip_int(n["board_ip"]),
                ("ue_rxpk", "host_mac"): mac_int(n["host_mac"]), ("ue_rxpk", "host_ip"): ip_int(n["host_ip"]),
                ("ue_rxpk", "host_port"): n["host_port"],
                ("ue_txs", "lead"): lead, ("ue_txs", "lag"): lag, ("ue_txs", "long_burst"): self.gate["long_burst"],
                ("ue_rxpk", "stat_en"): 1}
        for core, reg in STARTUP_ORDER:
            hw.wr(core, reg, vals[(core, reg)])
        # RE_DL packet addresses, the default RE geometry of the rate (RECFG changes it), rotation on
        for reg, v in (("board_mac", mac_int(n["board_mac"])), ("host_mac", mac_int(n["host_mac"])), ("board_ip", ip_int(n["board_ip"])),
                       ("host_ip", ip_int(n["host_ip"])), ("board_port", n["board_port"]), ("host_port", n["host_port"])):
            hw.wr("ue_fft", reg, v)
        if self.re.get("rate") != self.fs:           # another rate: back to that rate's default geometry (RECFG sets it again)
            self.re = {}
        self.re_cfg(self.re.get("nrb", 0), self.re.get("backoff", -1), self.re.get("rot_rx", 1), self.re.get("rot_tx", 1))
        hw.wr("ue_fft", "dsa", int(self.dsa or 0))
        hw.wr("ue_rxpk", "pattern", 0)
        hw.wr("ue_time", "loop_r", self.loop)
        hw.wr("ue_time", "rate61", int(self.fs == 61.44e6))
        hw.wr("ue_time", "test_mode", self.test_mode)
        bad = [(c, r) for c, r in STARTUP_ORDER if hw.rd(c, r) != vals[(c, r)] & ((1 << REG[c][r][1]) - 1)]
        if bad:
            raise Fault(f"register read-back mismatch: {bad}")
        log.info("start-up registers: board %s %s:%d host %s %s:%d, lead %d lag %d ticks, long_burst %d, rate %.2f MS/s, loop %d, test %d",
                 n["board_mac"], n["board_ip"], n["board_port"], n["host_mac"], n["host_ip"], n["host_port"], lead, lag,
                 self.gate["long_burst"], self.fs / 1e6, self.loop, self.test_mode)
        self.write_u9_regs("start-up")

    # ---------------- more ----
    def write_u9_regs(self, why):
        """the channel-processing cores' fixed set-up. Every SWITCH stays off: they belong to the UE program (REG_WRITE
        frames); UL_SRC / PRACH_SRC / ue_pdisp en are written here. Order: ue_recmux's ms_div first. Everything is
        read back; a difference is a Fault."""
        hw, n, u = self.hw, self.net, self.cfg["u9"]
        r61 = self.fs == 61.44e6
        N = 2048 if r61 else 4096
        vals = [("ue_recmux", "ms_div", u["ms_div"]),
                ("ue_recmux", "board_mac", mac_int(n["board_mac"])), ("ue_recmux", "host_mac", mac_int(n["host_mac"])),
                ("ue_recmux", "board_ip", ip_int(n["board_ip"])), ("ue_recmux", "host_ip", ip_int(n["host_ip"])),
                ("ue_recmux", "rec_port", n["rec_src_port"]),
                ("ue_recmux", "pl_base", u["pl_base"]), ("ue_recmux", "pl_ring", u["pl_ring"]),
                ("ue_recmux", "ul_rec_words", u["ul_rec_words"]),
                ("ue_jobdmx", "wd_lim", u["wd_lim"]),
                ("ue_ulsrc", "mode", 0), ("ue_ulsrc", "sym_gap", N + int(u["sym_gap_margin"])),
                ("ue_prtx", "mode", 0), ("ue_prtx", "n_fft", N), ("ue_prtx", "pk_gap", u["pk_gap"])]
        if "ue_ldpc_out" in REG and self.mapped("ue_ldpc_out"):
            vals.append(("ue_ldpc_out", "pl_base", u["ldpc_pl_base"]))
            if "pl_nohold" in REG["ue_ldpc_out"]:     # ue_ldpc_out 1.2: 0 = hold the TB result until its payload write
                                                      # is answered
                vals.append(("ue_ldpc_out", "pl_nohold", 0))
        keep = []                                     # registers on a FAB_RST stage reset: reg_keeper restores them
        if "ue_pdisp" in REG and self.mapped("ue_pdisp"):
            vals.append(("ue_pdisp", "en", u["pdisp_en"]))
            self.pdisp_want = int(u["pdisp_en"])
            keep.append(("ue_pdisp", "en", int(u["pdisp_en"])))
        if "ue_rarb" in REG and self.mapped("ue_rarb"):
            vals.append(("ue_rarb", "tmo", u["rarb_tmo"]))          # system reset (d8): written here only
            vals += [(c, r, v) for c, r, v in rarb_guard_regs(self.fs) if r in REG[c]]     # the ring's overwrite guards
        vals += [(c, r, v) for c, r, v in ul_hold_regs(self.fs, u) if c in REG and r in REG[c] and self.mapped(c)]
        ul = [(c, r, v) for c, r, v in ul_cfg_regs(self.fs, u, self.cfg["tx_sample_advance"].get(str(int(self.fs)), 0)) if c in REG and r in REG[c] and self.mapped(c)]
        vals += ul
        keep += ul
        hold_check(self.fs, u, self.gate["lead_ns"])
        fk = [(c, r, v) for c, r, v in fack_regs(self.fs, u, self.gate["lead_ns"]) if c in REG and r in REG[c] and self.mapped(c)]
        vals += fk                                            # ue_fack, en last
        keep += fk
        if self.fp is not None:                               # F-PUSCH DDR map, d_ul_f, epoch 0, daemon rows; kept
            try:
                fpv = fp_p10.write_cfg(self, why, why == "after rf_clk lock")
            except ValueError as e:
                raise Fault(str(e))
            vals += fpv
            keep += fpv
        for c, r, v in u.get("init", []):
            if c not in U9_CORES or r not in REG[c]:
                raise Fault(f"u9.init: {c}.{r} is not a register of a U9 core")
            vals.append((c, r, int(v)))
        for c, r, v in vals:
            hw.wr(c, r, int(v))
        bad = [(c, r, v, hw.rd(c, r)) for c, r, v in vals if hw.rd(c, r) != int(v) & ((1 << REG[c][r][1]) - 1)]
        if bad:
            raise Fault(f"U9 register read-back mismatch: {bad}")
        self.fab_src = dict(ul=0, prach=0)
        self.keep = {(c, r): int(v) & ((1 << REG[c][r][1]) - 1) for c, r, v in keep}
        hw.trace.ev("u9_regs", why=why, n=len(vals))
        self.sdfec_up(why)
        log.info("U9 registers (%s): records %s:%d -> %s:%d, ms_div %d, wd_lim %d, payload ring %#x + %#x, UL_SRC 0, PRACH_SRC 0 "
                 "(n_fft %d), pdisp en %d%s; UL config: %d registers (fft %d), kept over FAB_RST: %d; rarb tmo %d",
                 why, n["board_ip"], n["rec_src_port"], n["host_ip"], REC_HOST_PORT, u["ms_div"],
                 u["wd_lim"], u["pl_base"], u["pl_ring"], N, u["pdisp_en"], f", {len(u.get('init', []))} extra" if u.get("init") else "",
                 len(ul), N, len(self.keep), u["rarb_tmo"])

    def mapped(self, core):
        return self.hw.sim or core in getattr(self.hw, "mmio", {})

    def u9_state(self):
        hw = self.hw
        rs, jd, rm = hw.rd("ue_refork", "state"), hw.rd("ue_jobdmx", "state"), hw.rd("ue_recmux", "state")
        hm = hw.rd("ue_refork", "hmask_o")
        s = dict(re_host=rs >> 19 & 1, ring=rs >> 20 & 1, ssb_only=rs >> 21 & 1, grid=rs >> 16 & 1, iq_en=rs >> 17 & 1,
                 re_en=rs >> 18 & 1, tick_lead_hi=rs >> 24 & 0x7F, hostmask=f"{hm & ((1 << 40) - 1):#012x}",
                 fab_en=jd >> 3 & 0x1F, replay=jd >> 8 & 1, ul_open=jd >> 9 & 1, dead=jd >> 16 & 0xF, jd_phase=jd & 7,
                 rm_phase=(rm & 7) | (rm >> 14 & 1) << 3, rm_owner=rm >> 3 & 7, pl_queue=rm >> 6 & 0x3F, pl_drops=rm >> 16 & 0xFFFF,
                 ul_src=hw.rd("ue_ulsrc", "mode"), prach_src=hw.rd("ue_prtx", "mode"))
        if self.mapped("ue_pdisp"):
            s["pdisp_en"] = hw.rd("ue_pdisp", "en")
        for seg in U9_MEMS:
            if self.mapped(seg):
                s[f"mem_{seg}"] = BASE_9A[seg][1]
        s["ul_src_max"], s["prach_src_max"] = self.fab_src_max("ue_ulsrc"), self.fab_src_max("ue_prtx")
        if "ue_fack" in REG and self.mapped("ue_fack"):     # the host needs fack_en=1 before F-ACK is in force
            s["fack_en"], s["fack_epoch"] = hw.rd("ue_fack", "en"), hw.rd("ue_fack", "epoch")
        if self.fp is not None:                             # absent keys = 0 = F-PUSCH off for the host
            s.update(fp_p10.state_keys(self))
        ddr = hw.ddr_status()
        if ddr is not None:
            s["ddr_calib"] = ddr["calib"]
        s["all_off"] = int(s["re_host"] == 1 and s["ring"] == 0 and s["ssb_only"] == 0 and s["fab_en"] == 0 and s["replay"] == 0
                           and s["ul_src"] == 0 and s["prach_src"] == 0 and (hm & ((1 << 40) - 1)) == (1 << 40) - 1)
        return s

    def u9_counters(self):
        out = {}
        with self.lock:
            for c in U9_CORES:
                if not self.mapped(c):
                    continue
                for r, (off, bits) in sorted(REG[c].items()):
                    if c == "ue_recmux" and r in ("board_mac", "host_mac"):
                        continue
                    if c == "ue_ulgrant" and r in ("tab", "cnt"):      # table memories, not registers
                        continue
                    out[f"{c}.{r}"] = self.hw.rd(c, r)
            for c in getattr(self.hw, "fec", {}):
                for r in SDFEC_REG:
                    out[f"{c}.{r}"] = self.hw.fec_rd(c, r)
            out["sdfec_keeper.restores"] = getattr(self, "sdfec_restores", 0)
            out["reg_keeper.restores"] = getattr(self, "keep_restores", 0)
            if self.fp is not None:
                f = self.fp
                out.update({"fp.tab_lines": f.n_lines, "fp.tab_commits": f.n_commit, "fp.tab_refused": f.n_refused,
                            "fp_keeper.row_restores": f.row_restores, "fp.tab_lost": f.tab_lost})
        return out

    def sdfec_up(self, why):
        """every SD-FEC: ORDER 0 and all AXI streams on; read back, a difference is a Fault."""
        hw = self.hw
        bad, before = [], {}
        for c in getattr(hw, "fec", {}):
            before[c] = hw.fec_rd(c, "axis_enable")
            if hw.fec_rd(c, "order") != 0:
                hw.fec_wr(c, "order", 0)
            hw.fec_wr(c, "axis_enable", SDFEC_AXIS_ALL)
            if hw.fec_rd(c, "axis_enable") != SDFEC_AXIS_ALL:
                bad.append((c, hw.fec_rd(c, "axis_enable")))
        if bad:
            raise Fault(f"SD-FEC AXIS_ENABLE read-back mismatch: {bad}")
        self.sdfec_want = bool(getattr(hw, "fec", {}))
        log.info("SD-FEC (%s): AXIS_ENABLE 0x3F, ORDER 0 on %s (before: %s)", why, ", ".join(getattr(hw, "fec", {})) or "none",
                 {c: hex(v) for c, v in before.items()})

    def fab_src_max(self, core):
        """the largest UL_SRC / PRACH_SRC value this bitstream's core takes"""
        return (1 << REG[core]["mode"][1]) - 1

    def fab_src_set(self, ul=None, prach=None):
        """UL_SRC (ue_ulsrc mode) / PRACH_SRC (ue_prtx mode): 0 host, 1 fabric, 2 shadow (the fabric runs and reports a CRC
        record per symbol / PRACH, the host's samples are sent), 3 merge (fabric slots sent, host packets pass when
        the fabric is between packets); 2 / 3 only on cores with a 2-bit mode. Taken between packets by the cores.
        Back to 0 at every CONFIG and at exit. A value the core cannot take is refused (never truncated: 2 & 1 = 0
        would silently be host, 3 & 1 = 1 fabric without the fallback)."""
        for k, v, c in (("ul", ul, "ue_ulsrc"), ("prach", prach, "ue_prtx")):
            if v is not None and not 0 <= int(v) <= self.fab_src_max(c):
                raise Refused(f"FABSRC {k}={v}: this bitstream's {c} takes 0..{self.fab_src_max(c)}")
        with self.lock:
            if ul is not None:
                self.hw.wr("ue_ulsrc", "mode", int(ul))
                self.fab_src["ul"] = int(ul)
            if prach is not None:
                self.hw.wr("ue_prtx", "mode", int(prach))
                self.fab_src["prach"] = int(prach)
            log.info("FABSRC: UL_SRC %d PRACH_SRC %d", self.fab_src["ul"], self.fab_src["prach"])
            return dict(self.fab_src)

    def write_pins(self):
        """trx_ctrl: en stays 0; every pin at source 0 (low) unless --fe: source 5 (raw_tx = the gate) on pin 0 = PmodA pin 1
        = unit A's TX input."""
        v = 0
        if self.args.fe:
            v = (PIN_SRC_RAW_TX | (int(bool(self.args.fe_inv)) << 4)) << 0
        self.hw.wr("trx_ctrl", "en", 0)
        self.hw.wr("trx_ctrl", "pin_cfg", v)

    # ---------------- safety ----------------
    def tx_off_now(self, why):
        """TX enable off at once, without the lock (one idempotent 32-bit write): the gate follows (ue_txs forces it 0)."""
        try:
            self.hw.wr("ue_time", "tx_en", 0)
        finally:
            if self.tx_on:
                log.warning("TX disabled: %s", why)
            self.tx_on = False

    def safe_state(self, why):
        """TX off, stream stopped, test mode off, loop off, pins at source 0, trx_ctrl disabled."""
        hw = self.hw
        errs = []
        try:
            hw.wr("ue_time", "tx_en", 0)                 # first, without waiting for anybody
        except Exception as e:
            errs.append(f"ue_time.tx_en: {e!r}")
        got = self.lock.acquire(timeout=2.0)            # then the rest, after a command in flight (or 2 s at most)
        for core, reg in (("ue_time", "tx_en"), ("ue_time", "run"), ("ue_time", "test_mode"), ("ue_time", "loop_r"),
                          ("trx_ctrl", "pin_cfg"), ("trx_ctrl", "en")):
            try:
                hw.wr(core, reg, 0)
            except Exception as e:      # keep going: every other write still matters
                errs.append(f"{core}.{reg}: {e!r}")
        if self.rf_clk_ok:                              # the fabric's UL / PRACH sources off
            for core, reg in (("ue_ulsrc", "mode"), ("ue_prtx", "mode")):
                try:
                    hw.wr(core, reg, 0)
                except Exception as e:
                    errs.append(f"{core}.{reg}: {e!r}")
        self.tx_on = self.streaming = False
        self.test_mode = 0
        if got:
            self.lock.release()
        hw.trace.ev("safe_state", why=why)
        log.info("safe state (%s)%s", why, f" with errors {errs}" if errs else "")

    def latch(self, reason):
        self.fault = reason
        self.tx_off_now(f"fault: {reason}")
        log.error("FAULT latched (TX stays off, START refused until restart): %s", reason)

    # ---------------- stream ----------------
    def start(self):
        with self.lock:
            if self.fault:
                raise Refused(f"fault latched: {self.fault}; restart ue_radiod")
            hw = self.hw
            if self.streaming:                                   # START again restarts the counter
                self.tx_off_now("restart")
                hw.wr("ue_time", "run", 0)
                self.streaming = False
                time.sleep(0.001)
            self.u9_srst += 1                          # re-arm ue_jobdmx's frame / lane state (not FAB_EN, not
                                                       # counters)
            hw.wr("ue_jobdmx", "srst_seq", self.u9_srst)
            hw.wr("ue_time", "test_mode", self.test_mode)
            if self.ring is not None:                # ue_ringw ring A on
                self.ring.start()
            hw.wr("ue_time", "run", 1)
            self.streaming = True
            time.sleep(0.001)
            want = int(bool(self.tx_enable_cfg) and not self.args.no_tx)
            hw.wr("ue_time", "tx_en", want)
            self.tx_on = bool(want)
            st = self.u9_state()
            self.u9_start_state = st
            if not st["all_off"]:
                log.warning("U9 switches NOT all off at START (a previous host session left them? the host must write "
                            "FAB_EN 0 / STREAM2 default): %s", st)
            hw.trace.ev("u9_start", all_off=st["all_off"], fab_en=st["fab_en"], replay=st["replay"])
            log.info("START: stream on at %.2f MS/s, TX %s%s", self.fs / 1e6, "enabled" if want else "disabled",
                     ", TEST MODE" if self.test_mode else "")
            return want

    def stop(self, why="STOP"):
        with self.lock:
            hw = self.hw
            c = hw.rd("ue_time", "cnt_now") if self.streaming else 0
            self.tx_off_now(why)
            hw.wr("ue_time", "run", 0)
            if self.ring is not None:                # ue_ringw halted at STOP; ue_ringr stays on
                self.ring.stop(why)
            if self.test_mode:
                hw.wr("ue_time", "test_mode", 0)
                self.test_mode = 0
            self.streaming = False
            log.info("STOP (%s) at counter %d", why, c)
            return c

    # ---------------- RE geometry and tables ----
    def re_cfg(self, nrb, backoff, rot_rx, rot_tx):
        """N_RB (0 = the rate's default: 273 at 122.88, 106 at 61.44), FFT window back-off in samples (-1 = CP/8)."""
        r61 = self.fs == 61.44e6
        nmax = 106 if r61 else 273
        nrb = int(nrb) or nmax
        if not 1 <= nrb <= nmax:
            raise Refused(f"nrb {nrb} outside 1..{nmax} at this rate")
        cp1 = 144 if r61 else 288
        backoff = cp1 // 8 if int(backoff) < 0 else int(backoff)
        if not 0 <= backoff <= cp1:
            raise Refused(f"backoff {backoff} outside 0..{cp1}")
        hw, half = self.hw, 6 * nrb
        hw.wr("ue_rxp", "re_half", half); hw.wr("ue_fft", "re_half", half); hw.wr("ue_ifft", "re_half", half)
        hw.wr("ue_fft", "backoff", backoff); hw.wr("ue_fft", "rot_en", int(bool(rot_rx))); hw.wr("ue_ifft", "rot_en", int(bool(rot_tx)))
        hw.wr("ue_refork", "backoff", backoff)       # ue_refork's shadow grid self-check uses ue_fft's back-off
        # xfft config words: 0 = the core's own (back-loaded schedule). "ifft_sched": "uniform" selects (1,1,1,1,1,1) /
        # (1,1,1,1,1,0) for the TX IFFT: needed when the host applies the UE's digital TX gain to the REs (24 dB live),
        # because the back-loaded schedule overflows above about 4 x OAI's RE amplitude. The word is taken at the xfft
        # reset, i.e. at the next START.
        iw = int(self.cfg.get("ifft_cfg_ovr", 0))
        if not iw and self.cfg.get("ifft_sched", "planned") == "uniform":
            iw = 0x80000000 | ((0x155 if r61 else 0x555) << 9) | (11 if r61 else 12)
        hw.wr("ue_fft", "cfg_ovr", int(self.cfg.get("fft_cfg_ovr", 0))); hw.wr("ue_ifft", "cfg_ovr", iw)
        self.ifft_word = iw
        self.re = dict(nrb=nrb, backoff=backoff, rot_rx=int(bool(rot_rx)), rot_tx=int(bool(rot_tx)), rate=self.fs)
        n = 2048 if r61 else 4096
        # nominal window start -> first packet beat (ticks): measured values replace it after the first RE run
        lu, ll = hw.rd("ue_fft", "lat_up"), hw.rd("ue_fft", "lat_lo")
        if not lu:
            lu = (3 * n if r61 else 2 * n) + 180; ll = lu + (n - half)
        log.info("RECFG: nrb %d (N_RE %d) backoff %d rot_rx %d rot_tx %d, fft_lat %d / %d ticks", nrb, 12 * nrb, backoff, rot_rx, rot_tx, lu, ll)
        return dict(nrb=nrb, backoff=backoff, fft_lat=f"{lu},{ll}", re_tx_min_us=RE_TX_MIN_US, ifft_cfg=f"{iw:#x}")

    def re_tab(self, name, first, hexs):
        tabs = {"rot_dl": ("ue_fft", "rot_tbl", 28), "rot_ul": ("ue_ifft", "rot_tbl", 28), "ts": ("ue_fft", "ts_tbl", 4096)}
        if name not in tabs:
            raise Refused("RETAB rot_dl | rot_ul | ts")
        core, reg, size = tabs[name]
        n = len(hexs) // 8
        if len(hexs) % 8 or n == 0 or first < 0 or first + n > size:
            raise Refused(f"RETAB {name}: {n} entries from {first} outside 0..{size}")
        off = REG[core][reg][0]
        raw = bytes.fromhex(hexs)
        for i in range(n):
            self.hw._w32(core, off + 4 * (first + i), int.from_bytes(raw[4 * i:4 * i + 4], "little"))
        back = self.hw._r32(core, off + 4 * first)
        if back != int.from_bytes(raw[0:4], "little"):
            raise Fault(f"RETAB {name}: read-back {back:#x} differs")
        return n

    # ---------------- CONFIG ----------------
    def configure(self, p, hello):
        with self.lock:
            if self.streaming:
                raise Refused("CONFIG while streaming: STOP first (rate and addresses are latched at START)")
            rate = float(p.get("rate", self.fs))
            if min(abs(rate - r) for r in RATES) > 1:
                raise Refused(f"rate {rate:.0f} not offered (61440000 or 122880000)")
            rate = min(RATES, key=lambda r: abs(rate - r))
            if self.ring is not None:                # HP0 width guard at every CONFIG
                self.ring.afi_guard()
            test = int(p.get("test", 0))
            if test and not self.args.allow_test_mode:
                raise Refused("test mode refused: ue_radiod runs without --allow-test-mode (only without a front end)")
            loop = 1 if int(p.get("loop", 0)) else 0
            lb = int(p.get("long_burst", 0))
            if lb < 0:
                if not test:
                    raise Refused("long_burst off (-1) only in test mode")
                lb = LONG_BURST_OFF
            lead_ns = float(p.get("lead_ns", self.cfg["lead_ns"]))
            lag_ns = float(p.get("lag_ns", self.cfg["lag_ns"]))
            if not (0 < lead_ns <= 100000 and 0 < lag_ns <= 100000):
                raise Refused("lead_ns / lag_ns out of range")
            for k in ("rx_freq", "tx_freq"):
                if k in p and nyquist_zone(float(p[k]) / 1e6) != self.zone:
                    raise Refused(f"{k} {float(p[k]):.0f} Hz is outside Nyquist zone {self.zone} of this load")
            for k, lo, hi in (("dsa", DSA_MIN, DSA_MAX), ("vop_ua", VOP_MIN, VOP_MAX)):
                if k in p and not lo <= int(p[k]) <= hi:
                    raise Refused(f"{k} {p[k]} outside {lo}..{hi}")
            # take the values, then write (everything validated first: a refused CONFIG changes nothing)
            n = self.net
            for k in ("host_ip", "host_port", "cap_port", "host_mac"):
                if k in hello:
                    n[k] = hello[k]
            if "host_mac" in p:
                n["host_mac"] = p["host_mac"]
            self.fs, self.test_mode, self.loop = rate, test, loop
            self.gate = dict(lead_ns=lead_ns, lag_ns=lag_ns, long_burst=lb)
            self.tx_enable_cfg = int(p.get("tx_enable", 1))
            self.write_startup_regs()
            # the receive attenuation first: the converters come up with 0 dB, and a strong cell would over-range the ADC
            # during a change of the carrier (the retune then reports converter flags and CONFIG is refused)
            if "dsa" in p:
                self.set_dsa(int(p["dsa"]))
            elif "rx_gain" in p:
                self.set_dsa(self.gain_to_dsa(float(p["rx_gain"])))
            if "rx_freq" in p or "tx_freq" in p:
                rx = float(p.get("rx_freq", self.carrier["rx"] * 1e6)) / 1e6
                tx = float(p.get("tx_freq", self.carrier["tx"] * 1e6)) / 1e6
                if abs(rx - self.carrier["rx"]) > 1e-6 or abs(tx - self.carrier["tx"]) > 1e-6:
                    time.sleep(0.005)                # the attenuator has settled before the flags are cleared and watched
                    self.retune(rx, tx)
            if "vop_ua" in p:
                self.set_vop(int(p["vop_ua"]))
            tsa = int(self.cfg["tx_sample_advance"].get(str(int(rate)), 0))
            return dict(tx_sample_advance=tsa, dsa=self.dsa, loop=loop, test=test, rate=int(rate),
                        long_burst=lb, tx_enable=self.tx_enable_cfg)

    # ---------------- more ----
    def retune(self, rx_mhz, tx_mhz):
        """Mixer-only retune of DAC A and ADC A: MixerSettings (Freq, same zone signs) + UpdateEvent(EVENT_MIXER). Never
        NyquistZone / SetupFIFO / set_carrier after MTS. that drops the NCO phase sync of the bring-up (irrelevant
        for 1x1; the FIFO latencies MTS fixed are not touched by a mixer update)."""
        with self.lock:
            for f in (rx_mhz, tx_mhz):
                if nyquist_zone(f) != self.zone:
                    raise Refused(f"{f:.6f} MHz is in Nyquist zone {nyquist_zone(f)}, the converters are set up for zone "
                                  f"{self.zone}: a zone change needs NyquistZone + SetupFIFO = a new load and MTS")
            hw, X = self.hw, self.hw.EV
            ds, as_ = mixer_signs(self.zone)
            n0 = len(getattr(hw, "rf_calls", []))
            hw.rf_flags(clear=True)
            try:
                blk = hw.rf.dac_tiles[DAC_BLK[0]].blocks[DAC_BLK[1]]
                ms = blk.MixerSettings
                ms.update(Freq=ds * tx_mhz, EventSource=X["IMM"])
                blk.MixerSettings = ms
                blk.UpdateEvent(X["MIXER"])
                blk = hw.rf.adc_tiles[ADC_BLK[0]].blocks[ADC_BLK[1]]
                ms = blk.MixerSettings
                ms.update(Freq=as_ * rx_mhz, EventSource=X["TILE"])
                blk.MixerSettings = ms
                blk.UpdateEvent(X["MIXER"])
            except Exception as e:
                raise Fault(f"mixer update failed: {e!r}")
            c = hw.rd("ue_time", "cnt_now") if self.streaming else 0
            self.carrier = {"rx": rx_mhz, "tx": tx_mhz}
            self.retunes += 1
            rb = (hw.rf.dac_tiles[DAC_BLK[0]].blocks[DAC_BLK[1]].MixerSettings["Freq"],
                  hw.rf.adc_tiles[ADC_BLK[0]].blocks[ADC_BLK[1]].MixerSettings["Freq"])
            chk = self.post_retune_check(n0)
            hw.trace.ev("retune", rx=rx_mhz, tx=tx_mhz, at=c, readback=rb, check=chk)
            log.info("retune %d (mixer only): RX %.6f TX %.6f MHz at counter %d, read-back DAC %s ADC %s MHz, check %s",
                     self.retunes, rx_mhz, tx_mhz, c, rb[0], rb[1], chk)
            return c

    def post_retune_check(self, n0):
        """After a retune: (1) no FIFO-touching call was made (sim: the fake's call log; board: by construction); (2) the
        converters' interrupt flags (FIFO over/underflow, datapath) stayed clear; (3) the MTS report equals the
        bring-up's. NOTE (3): libxrfdc v2020.2 has no read-only latency read, so (3) cannot see a later change by
        itself; (2) is the live check."""
        calls = [c for _, c in getattr(self.hw, "rf_calls", [])[n0:]]
        bad = [c for c in calls if c.endswith(("SetupFIFO", "NyquistZone"))]
        if bad:
            raise Fault(f"FIFO / zone call during a retune: {bad}")
        fl = self.hw.rf_flags(clear=True)
        if any(fl.values()) and self.cfg.get("retune_flag_check", "strict") != "strict":
            log.warning("converter flags after the retune (retune_flag_check=warn): %s", {k: hex(v) for k, v in fl.items()})
        elif any(fl.values()):
            raise Fault(f"converter flags set after the retune (FIFO / datapath): { {k: hex(v) for k, v in fl.items()} }")
        rep = {k: v["latency"] for k, v in self.mts.report().items()}
        if rep != self.mts_base:
            raise Fault(f"MTS latencies changed: {self.mts_base} -> {rep}")
        return dict(flags="clear", mts=rep, mts_note="report = sync-time values (no read-only re-measure in v2020.2)")

    # ---------------- gain / level ----------------
    def gain_to_dsa(self, g):
        """The plugin's rule (rfsoc_set_gains): attenuation = rx_gain_max - gain, 0..27 dB, 1 dB steps."""
        gm = float(self.args.rx_gain_max if self.args.rx_gain_max is not None else self.cfg["rx_gain_max"])
        return int(max(DSA_MIN, min(DSA_MAX, round(gm - g))))

    def set_dsa(self, att):
        with self.lock:
            att = int(att)
            if not DSA_MIN <= att <= DSA_MAX:
                raise Refused(f"DSA {att} dB outside {DSA_MIN}..{DSA_MAX}")
            blk = self.hw.rf.adc_tiles[ADC_BLK[0]].blocks[ADC_BLK[1]]
            try:
                d = blk.DSA
                d["Attenuation"] = float(att)
                blk.DSA = d
                rb = blk.DSA["Attenuation"]
            except Exception as e:
                raise Fault(f"DSA write failed: {e!r}")
            if abs(rb - att) > 0.5:
                raise Fault(f"DSA read-back {rb} dB != {att} dB")
            self.dsa = att
            try:
                self.hw.wr("ue_fft", "dsa", int(att))      # mirror in the RE_DL header (aux3)
            except Exception:
                pass
            log.info("ADC A DSA %d dB (read-back %.1f)", att, rb)
            return att

    def set_vop(self, ua):
        with self.lock:
            ua = int(ua)
            if not VOP_MIN <= ua <= VOP_MAX:
                raise Refused(f"VOP {ua} uA outside {VOP_MIN}..{VOP_MAX}")
            blk = self.hw.rf.dac_tiles[DAC_BLK[0]].blocks[DAC_BLK[1]]
            try:   # PYNQ 4.0's block-level SetDACVOP wrapper raises a ctype TypeError: call the C function directly
                import xrfdc
                xrfdc._safe_wrapper("XRFdc_SetDACVOP", self.hw.rf._instance, DAC_BLK[0], DAC_BLK[1], ua)
            except Exception as e:
                raise Fault(f"VOP write failed: {e!r}")
            try:   # PYNQ 4.0's xrfdc declares OutputCurr as int* but the C call wants u32*: the read-back raises TypeError
                rb = blk.OutputCurr
            except Exception as e:
                rb = f"not readable ({type(e).__name__})"
            self.vop = ua
            log.info("DAC A VOP %d uA (OutputCurr read-back %s)", ua, rb)
            return ua

    # ---------------- capture ----------------
    def cap_arm(self, at, n):
        with self.lock:
            nmax = int(self.fs * CAP_MAX_S)
            if not (0 < n <= nmax) or n % 2:
                raise Refused(f"capture length {n}: even, 2..{nmax} samples (20 ms)")
            if at == "now":
                t0 = self.hw.rd("ue_time", "cnt_now") if self.streaming else 0
            else:
                t0 = int(at)
            self.hw.capture(t0, n, self.fs)
            self.cap = dict(id=self.cap["id"] + 1, state="done" if self.hw.sim else "armed", t0=t0, n=n)
            log.info("capture %d armed at counter %d, %d samples", self.cap["id"], t0, n)
            return self.cap

    def cap_send(self):
        """Sim: send the capture as CAP_IQ packets (UQ1 type 3, FIRST / LAST, aux0 capture id, aux1 offset) to the host's
        cap_port. Board: the MM2S read-out into the packetiser (not built yet)."""
        if self.cap["state"] != "done":
            raise Refused("no finished capture")
        if not self.hw.sim:
            raise Refused("CAP_IQ packetiser not built in this bitstream")
        t0, n, cid = self.cap["t0"], self.cap["n"], self.cap["id"]
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        dst = (self.net["host_ip"], int(self.net["cap_port"]))
        k = seq = 0
        while k < n:
            m = min(1920, n - k)
            fl = (1 if k == 0 else 0) | (2 if k + m >= n else 0)
            hdr = struct.pack("<HBBHHIIQIIIH", 0x5155, 1, 3, fl, m, seq, cid, t0 + k, k, 0, 0, 0)
            assert len(hdr) == 38
            body = struct.pack(f"<{m}I", *self.hw.cap_samples(k, m))
            s.sendto(hdr + body, dst)
            k += m
            seq += 1
            if seq % 32 == 0:
                time.sleep(0.0005)
        s.close()
        log.info("capture %d sent: %d CAP_IQ packets to %s:%d", cid, seq, *dst)
        return seq

    # ---------------- counters ----------------
    def counters(self):
        with self.lock:
            hw = self.hw
            c = {k: hw.rd("ue_txs", k) for k in TXS_COUNTERS}
            for k in ("rx_frames", "rx_tx_iq", "rx_bad_len", "rx_keepalive", "rx_arp", "rx_other"):
                c["rxp_" + k] = hw.rd("ue_rxp", k)
            for k in ("rx_pkts", "rx_drops", "stat_pkts"):
                c["rxpk_" + k] = hw.rd("ue_rxpk", k)
            for k in ("tx_rx_frames", "tx_arp_frames", "tx_cap_frames", "arp_replaced"):
                c["mux_" + k] = hw.rd("ue_txmux", k)
            c["mux_tx_re_frames"] = hw.rd("ue_txmux", "tx_re_frames")
            c["rxp_rx_re_ul"] = hw.rd("ue_rxp", "rx_re_ul"); c["rxp_rx_reg"] = hw.rd("ue_rxp", "rx_reg")
            for k in FFT_COUNTERS:
                c["fft_" + k] = hw.rd("ue_fft", k)
            for k in IFFT_COUNTERS:
                c["ifft_" + k] = hw.rd("ue_ifft", k)
            c["cnt_now"] = hw.rd("ue_time", "cnt_now")
            c["pps_n"] = hw.rd("ue_time", "pps_n")
            c["pps_delta"] = hw.rd("ue_time", "pps_delta")
            c["pps_latch"] = hw.rd("ue_time", "pps_latch")
            c["trx_state"] = hw.rd("trx_ctrl", "state")
            c.update(hw.mac_counters())
            if hw.has_xg:
                ls = self.link_status()
                c["link"] = int(ls["rx_block_lock"] and ls["rx_status"])
            else:                                    # 'link' = the board -> software ring is on
                c["link"] = int(bool(self.ring and self.ring.w_en))
            if self.ring is not None:
                c.update(self.ring.stats())
            c["streaming"], c["tx_on"], c["test_mode"], c["loop"] = int(self.streaming), int(self.tx_on), self.test_mode, self.loop
            c["dsa"], c["retunes"], c["fault"] = self.dsa, self.retunes, (self.fault or "none").replace(" ", "_")[:60]
            for k in REFORK_COUNTERS:
                c["rf_" + k] = hw.rd("ue_refork", k)
            c["rxp_rx_job"], c["rxp_rx_job_drop"] = hw.rd("ue_rxp", "rx_job"), hw.rd("ue_rxp", "rx_job_drop")
            c["mux_tx_rec_frames"] = hw.rd("ue_txmux", "tx_rec_frames")
            for k in ("host_ign", "dropped", "errs"):
                c["ulsrc_" + k] = hw.rd("ue_ulsrc", k)
            for k in ("collide", "bad", "host_ign", "wd"):
                c["prtx_" + k] = hw.rd("ue_prtx", k)
            st = self.u9_state()
            for k in ("all_off", "re_host", "ring", "ssb_only", "fab_en", "replay", "dead", "ul_src", "prach_src", "ddr_calib"):
                if k in st:
                    c["u9_" + k] = st[k]
            return c

    def gate_history(self):
        hw = self.hw
        return {h: [hw.rd("ue_txs", h, i) for i in range(HIST_DEPTH)] for h in ("rise_hist", "fall_hist", "first_hist")}


# =====================================================================================================================
# The control server
# =====================================================================================================================
class Server:
    HB_TIMEOUT = 1.0          # no line for 1 s after START -> STOP, TX off

    def __init__(self, radio, args):
        self.r, self.args = radio, args
        self.stop_flag = threading.Event()
        self.client = None
        self.client_lock = threading.Lock()
        self.last_line = 0.0
        self.started = False
        self.hb_lost = False

    def serve(self):
        ls = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        ls.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        ls.bind((self.args.bind, self.args.port))
        ls.listen(2)
        ls.settimeout(0.2)
        log.info("control: listening on %s:%d", self.args.bind, self.args.port)
        threading.Thread(target=self.watchdog, daemon=True, name="watchdog").start()
        if self.args.stats_s > 0:
            threading.Thread(target=self.stats_loop, daemon=True, name="stats").start()
        threading.Thread(target=self.reg_keeper, daemon=True, name="reg_keeper").start()
        print("UE_RADIOD_READY", flush=True)
        while not self.stop_flag.is_set():
            try:
                cs, addr = ls.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            with self.client_lock:
                busy = self.client is not None
                if not busy:
                    self.client = cs            # claimed here, so a third connection sees "busy" at once
            if busy:
                log.warning("control: second client %s refused (one client at a time)", addr)
                try:
                    cs.sendall(b"ERR busy: another client is connected\n")
                finally:
                    cs.close()
                continue
            th = threading.Thread(target=self.handle, args=(cs, addr), daemon=True, name="client")
            th.start()
        ls.close()
        with self.client_lock:
            cs = self.client
        if cs is not None:
            try:
                cs.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            for _ in range(100):
                if self.client is None:
                    break
                time.sleep(0.02)

    def watchdog(self):
        """Every 20 ms: after START, no line for HB_TIMEOUT -> TX off first (no lock), then STOP and drop the client."""
        while not self.stop_flag.is_set():
            time.sleep(0.02)
            if self.started and self.client is not None:
                age = time.time() - self.last_line
                if age > self.HB_TIMEOUT:
                    self.r.tx_off_now(f"no heartbeat for {age:.3f} s")
                    self.r.hw.trace.ev("hb_timeout", age=round(age, 4))
                    log.warning("no heartbeat for %.3f s -> STOP, TX disabled", age)
                    try:
                        self.r.stop("heartbeat lost")
                    except Exception as e:
                        log.error("STOP after heartbeat loss failed: %r", e)
                    self.started = False
                    self.hb_lost = True
                    with self.client_lock:
                        if self.client is not None:
                            try:
                                self.client.shutdown(socket.SHUT_RDWR)
                            except OSError:
                                pass

    def reg_keeper(self):
        """A stage reset (FAB_RST) clears the AXI-Lite registers of the cores behind it. Every 2 ms: keep_once() writes them
        again."""
        while not self.stop_flag.wait(0.002):
            try:
                self.keep_once()
            except Exception as e:
                log.error("reg_keeper: %r", e)
                self.stop_flag.wait(1.0)

    def keep_once(self):
        """one keeper pass: the SD-FEC streams (sdfec_keep), then the registers in r.keep (written by write_u9_regs; a
        client REGW of one of them changes the kept value): one sentinel per core is read; for a core whose sentinel
        differs, every kept register that differs is written back (read again under the lock). Returns the number of
        registers restored."""
        r = self.r
        self.sdfec_keep()
        if getattr(r, "fp", None) is not None and r.rf_clk_ok:
            fp_p10.keep_rows(r)                                     # a lost table gets tab_gen (word 1023) 0)
        keep = getattr(r, "keep", None)
        if not keep or not r.rf_clk_ok:
            return 0
        # one sentinel read per core (its first non-zero kept register; a reset clears the whole core): few AXI reads
        # into cores that a stage reset hits; only a core whose sentinel changed is read in full
        sent = {}
        for k, v in list(keep.items()):
            if v and k[0] not in sent:
                sent[k[0]] = (k, v)
        hit = {c for c, (k, v) in sent.items() if r.hw.rd(*k) != v}
        if not hit:
            return 0
        bad = [k for k, v in list(keep.items()) if k[0] in hit and r.hw.rd(*k) != v]
        done = []
        with r.lock:
            for k in bad:
                v = r.keep.get(k)
                if v is not None and r.hw.rd(*k) != v:
                    r.hw.wr(k[0], k[1], v)
                    done.append(k)
        if done:
            r.keep_restores = getattr(r, "keep_restores", 0) + 1
            n = r.keep_restores
            if n <= 20 or n % 100 == 0:
                cores = sorted({c for c, _ in done})
                log.info("reg_keeper: %d registers of %s were reset (FAB_RST stage reset): restored (%d times)",
                         len(done), ", ".join(cores), n)
        return len(done)

    def sdfec_keep(self):
        """WORKAROUND companion of sdfec_up: an SD-FEC reset (encoder: FAB_RST UL; decoders: rst_d8) sets AXIS_ENABLE
        back to 0x09 (DIN / DOUT off). Every 2 ms (from reg_keeper's loop): restore 0x3F where it differs."""
        r = self.r
        if not (getattr(r, "sdfec_want", False) and r.rf_clk_ok):
            return
        for c in r.hw.fec:
            if r.hw.fec_rd(c, "axis_enable") == SDFEC_AXIS_ALL:
                continue
            with r.lock:
                v = r.hw.fec_rd(c, "axis_enable")
                if v != SDFEC_AXIS_ALL:
                    r.hw.fec_wr(c, "axis_enable", SDFEC_AXIS_ALL)
                    r.sdfec_restores = getattr(r, "sdfec_restores", 0) + 1
                    k = r.sdfec_restores
                    if k <= 20 or k % 100 == 0:
                        log.info("sdfec_keeper: %s AXIS_ENABLE was %#x (SD-FEC reset): restored to 0x3F (%d times)", c, v, k)

    def stats_loop(self):
        while not self.stop_flag.wait(self.args.stats_s):
            try:
                c = self.r.counters()
                log.info("STATS %s", " ".join(f"{k}={v}" for k, v in c.items()))
            except Exception as e:
                log.error("counter read failed: %r", e)

    def handle(self, cs, addr):
        cs.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        cs.settimeout(0.05)
        with self.client_lock:
            self.client = cs
        self.last_line = time.time()
        self.started = False
        self.hb_lost = False
        hello = {}
        log.info("control: client %s:%d connected", *addr)
        buf = b""
        why = "client closed the connection"
        try:
            while not self.stop_flag.is_set():
                try:
                    d = cs.recv(4096)
                except socket.timeout:
                    if self.client is None:
                        break
                    continue
                except OSError as e:
                    why = f"socket error {e!r}"
                    break
                if not d:
                    if self.hb_lost:
                        why = "heartbeat lost"
                    break
                buf += d
                done = False
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    self.last_line = time.time()
                    line = line.decode(errors="replace").strip()
                    if not line:
                        continue
                    if line.startswith("HB"):
                        self.r.hw.trace.ev("hb")
                        continue
                    rep, done = self.command(line, hello)
                    try:
                        cs.sendall((rep + "\n").encode())
                    except OSError:
                        done = True
                    if done:
                        why = "BYE"
                        break
                if done:
                    break
        finally:
            with self.client_lock:
                self.client = None
            self.started = False
            try:
                cs.close()
            except OSError:
                pass
            if self.r.streaming or self.r.tx_on:
                self.r.tx_off_now(f"client gone ({why})")
                try:
                    self.r.stop(f"client gone ({why})")
                except Exception as e:
                    log.error("STOP after client loss failed: %r", e)
            elif self.r.test_mode:
                self.r.hw.wr("ue_time", "test_mode", 0)
                self.r.test_mode = 0
            # UL_SRC / PRACH_SRC back to host when the client leaves (the glue's exit FABSRC 0 comes after its BYE and
            # never arrives: c4final left 2 / 2, U9STATE all_off 0 between sessions). Daemon-owned AXI-Lite.
            fs = getattr(self.r, "fab_src", None)
            if fs and (fs.get("ul") or fs.get("prach")):
                try:
                    self.r.fab_src_set(0, 0)
                except Exception as e:
                    log.error("FABSRC 0 / 0 after client loss failed: %r", e)
            log.info("control: client gone (%s) -> stream stopped, TX disabled", why)

    def command(self, line, hello):
        """One command -> (reply, close?). ERR on a validation problem (TX off if it was on); a hardware problem latches
        a fault (TX off, START refused)."""
        r = self.r
        cmd = line.split()[0].upper()
        p = kv(line)
        self.r.hw.trace.ev("cmd", line=line[:200])
        log.info("ctl <- %s", line[:200])
        try:
            if cmd == "HELLO":
                if int(p.get("wire", 1)) != 1:
                    raise Refused(f"wire version {p.get('wire')} != 1")
                if p.get("bit", "ue_u3") not in ("ue_u3", "ue_u4", "ue_9a"):
                    raise Refused(f"client expects bitstream {p.get('bit')}, this is ue_9a (serves ue_u4 and ue_u3 clients too)")
                hello.clear()
                hip = p.get("host_ip")
                if hip and hip not in ("0.0.0.0", "*"):
                    hello["host_ip"] = hip
                elif hip:
                    log.warning("HELLO host_ip=%s (plugin bind_ip unset): using the configured host IP %s", hip, r.net["host_ip"])
                for k in ("host_port", "cap_port"):
                    if k in p:
                        hello[k] = int(p[k])
                cp = hello.get("cap_port", r.net["cap_port"])
                if cp in (REC_HOST_PORT, r.net["rec_src_port"]):
                    log.warning("HELLO cap_port=%d is a U9 record port (records -> host %d from board %d): CAP_IQ packets "
                                "would mix with records; U9 clients use 50134 (capture is not in the bitstream anyway)",
                                cp, REC_HOST_PORT, r.net["rec_src_port"])
                if "host_mac" in p:
                    hello["host_mac"] = p["host_mac"]
                rep = (f"OK HELLO board=ue_radiod wire=1 hdr=38 bit=ue_9a sim={int(r.hw.sim)} "
                       f"mts={'ok' if r.mts_done else 'no'} fault={'yes' if r.fault else 'no'} "
                       f"rec_port={REC_HOST_PORT} rec_src={r.net['rec_src_port']} cap_port={cp}")
            elif cmd == "CONFIG":
                o = r.configure(p, hello)
                rep = "OK CONFIG " + " ".join(f"{k}={v}" for k, v in o.items())
            elif cmd == "START":
                tx = r.start()
                self.started = True
                self.last_line = time.time()
                rep = f"OK START tx={tx}"
            elif cmd == "STOP":
                c = r.stop("STOP")
                self.started = False
                rep = f"OK STOP at={c}"
            elif cmd == "FREQ":
                rx = float(p.get("rx", r.carrier["rx"] * 1e6)) / 1e6
                tx = float(p.get("tx", r.carrier["tx"] * 1e6)) / 1e6
                c = r.retune(rx, tx)
                rep = f"OK FREQ at={c} rx={rx * 1e6:.0f} tx={tx * 1e6:.0f}"
            elif cmd == "GAIN":
                if "dsa" in p:
                    att = int(p["dsa"])
                else:
                    att = r.gain_to_dsa(float(p.get("rx", r.cfg["rx_gain_max"])))
                if "tx" in p:
                    log.info("GAIN tx=%s ignored: the TX level is fixed (VOP at CONFIG; the UE program scales the signal)", p["tx"])
                att = r.set_dsa(att)
                c = r.hw.rd("ue_time", "cnt_now") if r.streaming else 0
                rep = f"OK GAIN at={c} dsa={att}"
            elif cmd == "RECFG":
                o = r.re_cfg(p.get("nrb", 0), p.get("backoff", -1), int(p.get("rot_rx", 1)), int(p.get("rot_tx", 1)))
                rep = "OK " + " ".join(f"{k}={v}" for k, v in o.items())
            elif cmd == "RETAB":
                w = line.split()
                if len(w) != 4:
                    raise Refused("RETAB <rot_dl|rot_ul|ts> <first> <hex>")
                rep = f"OK RETAB n={r.re_tab(w[1].lower(), int(w[2]), w[3])}"
            elif cmd == "VOP":
                rep = f"OK VOP ua={r.set_vop(int(p.get('ua', 0)))}"
            elif cmd in ("STATS", "COUNTERS"):
                c = r.counters()
                rep = f"OK STATS late={c['tx_late_pkts']} underflow={c['tx_underflow_events']} " + \
                      " ".join(f"{k}={v}" for k, v in c.items())
            elif cmd == "GATES":
                h = r.gate_history()
                rep = "OK GATES " + " ".join(f"{k}={','.join(map(str, v))}" for k, v in h.items())
            elif cmd == "CAP":
                sub = (line.split() + [""])[1].lower()
                if sub.startswith("arm"):
                    st = r.cap_arm(p.get("arm", "now"), int(p.get("n", 0)))
                    rep = f"OK CAP id={st['id']} state={st['state']} ts={st['t0']} n={st['n']}"
                elif sub == "status":
                    st = r.cap
                    rep = f"OK CAP id={st['id']} state={st['state']} ts={st.get('t0', 0)} n={st.get('n', 0)}"
                elif sub == "read":
                    off, n = int(p.get("off", 0)), min(256, int(p.get("n", 16)))
                    if r.cap["state"] != "done" or off + n > r.cap["n"]:
                        raise Refused("no finished capture / outside it")
                    data = struct.pack(f"<{n}I", *r.hw.cap_samples(off, n)).hex()
                    rep = f"OK CAP id={r.cap['id']} ts={r.cap['t0'] + off} n={n} data={data}"
                elif sub == "send":
                    rep = f"OK CAP id={r.cap['id']} sent={r.cap_send()}"
                else:
                    raise Refused("CAP arm=now|<counter> n=<samples> | status | read off= n= | send")
            # ---------------- more ----
            elif cmd == "U9STATE":
                rep = "OK U9STATE " + " ".join(f"{k}={v}" for k, v in r.u9_state().items())
            elif cmd == "U9STATS":
                rep = "OK U9STATS " + " ".join(f"{k}={v}" for k, v in r.u9_counters().items())
            elif cmd in ("REGR", "REGW"):
                core, reg = p.get("core", ""), p.get("reg", "")
                if core not in REG or reg not in REG[core] or not r.mapped(core):
                    raise Refused(f"{cmd}: no register {core}.{reg} in this bitstream")
                if cmd == "REGW":
                    if r.fp is not None and (core, reg) in fp_p10.DAEMON_REGS:
                        raise Refused(f"REGW {core}.{reg}: daemon-owned (F-PUSCH DDR map / LC rows / deadlines, P10)")
                    if core == "ue_fack" and reg == "en" and r.streaming:
                        raise Refused("REGW ue_fack.en only while stopped (the enable changes at CONFIG, UL idle)")
                    if core not in U9_CORES:
                        raise Refused(f"REGW only for U9 cores (not {core}: U4 cores are the daemon's own, RF safety)")
                    with r.lock:
                        r.hw.wr(core, reg, int(p["val"], 0))
                        if (core, reg) in getattr(r, "keep", {}):     # a deliberate change: the keeper keeps the new value
                            r.keep[(core, reg)] = int(p["val"], 0) & ((1 << REG[core][reg][1]) - 1)
                    if core == "ue_pdisp" and reg == "en":
                        r.pdisp_want = int(p["val"], 0) & 1
                    log.warning("REGW %s.%s = %s (by the client)", core, reg, p["val"])
                v = r.hw.rd(core, reg, int(p["idx"]) if "idx" in p else None)
                rep = f"OK {cmd} core={core} reg={reg} val={v:#x}"
            elif cmd in ("MEMR", "MEMW"):
                w = line.split()
                seg = p.get("seg", w[1] if len(w) > 1 else "")
                if seg not in U9_MEMS:
                    raise Refused(f"{cmd} seg=<{'|'.join(U9_MEMS)}> first=<word> n=<words> | hex=<8 hex digits per LE word>")
                if not r.mapped(seg):            # say so instead of the usage text
                    raise Refused(f"{cmd} {seg}: table window not mapped on this bitstream")
                first, size = int(p.get("first", 0)), BASE_9A[seg][1] // 4
                if cmd == "MEMW":
                    raw = bytes.fromhex(p.get("hex", ""))
                    nw = len(raw) // 4
                    if len(raw) % 4 or nw == 0 or first < 0 or first + nw > size:
                        raise Refused(f"MEMW {seg}: {nw} words from {first} outside 0..{size}")
                    with r.lock:
                        for i in range(nw):
                            r.hw._w32(seg, 4 * (first + i), int.from_bytes(raw[4 * i:4 * i + 4], "little"))
                        back = r.hw._r32(seg, 4 * first)
                    if back != int.from_bytes(raw[0:4], "little"):
                        raise Fault(f"MEMW {seg}: read-back {back:#x} differs")
                    r.hw.trace.ev("memw", seg=seg, first=first, n=nw)
                    rep = f"OK MEMW seg={seg} n={nw}"
                else:
                    nw = min(256, int(p.get("n", 16)))
                    if first < 0 or first + nw > size:
                        raise Refused(f"MEMR {seg}: {nw} words from {first} outside 0..{size}")
                    with r.lock:
                        d = b"".join(r.hw._r32(seg, 4 * (first + i)).to_bytes(4, "little") for i in range(nw))
                    rep = f"OK MEMR seg={seg} first={first} n={nw} hex={d.hex()}"
            elif cmd == "FPTAB" and r.fp is not None:      # only with ue_ulgrant (else "unknown command" as before)
                rep = fp_p10.fptab(r, line, p)
            elif cmd == "FABSRC":
                o = r.fab_src_set(*(None if p.get(k) is None else int(p[k], 0) for k in ("ul", "prach")))
                rep = f"OK FABSRC ul={o['ul']} prach={o['prach']}"
            elif cmd == "BYE":
                if r.streaming or r.tx_on:
                    r.stop("BYE")
                return "OK BYE", True
            else:
                return "ERR unknown command", False
            log.info("ctl -> %s", rep[:300])
            return rep, False
        except Refused as e:
            # any ERR turns TX off. except a refused MEMR - a read of a table window has no RF effect and changes
            # nothing the board sends; and a refused FPTAB - nothing is acknowledged (tab_gen 0 / no OK), so the board
            # cannot serve those tables
            if r.tx_on and cmd not in ("MEMR", "FPTAB"):
                r.tx_off_now(f"refused {cmd}: {e}")
            log.warning("ctl -> ERR %s", e)
            return f"ERR {e}", False
        except Exception as e:                 # Fault or anything unexpected = hardware state unknown
            r.latch(f"{cmd}: {e}")
            return f"ERR fault: {e}", False


# =====================================================================================================================
def board_busy(cfg, args):
    """does another program own the radio?"""
    if args.sim:
        return "another radio service is active (simulated, --sim-agent-active)" if args.sim_agent_active else None
    try:
        st = subprocess.run(["systemctl", "is-active", cfg["agent_unit"]], capture_output=True, text=True, timeout=10).stdout.strip()
    except Exception as e:
        return f"cannot ask systemd about {cfg['agent_unit']}: {e!r}"
    if st in ("active", "activating", "reloading", "deactivating"):
        return f"{cfg['agent_unit']} is {st}: stop it first (ue_radiod_wrapper.sh does, and restarts it afterwards)"
    me = os.getpid()
    anc, q = set(), me                       # another ue_radiod.py
    for _ in range(32):
        anc.add(q)
        try:
            q = int(open(f"/proc/{q}/stat").read().rsplit(")", 1)[1].split()[1])
        except Exception:
            break
        if q <= 1:
            break
    out = subprocess.run(["pgrep", "-f", r"python3? .*ue_radiod\.py"], capture_output=True, text=True).stdout.split()
    other = [int(x) for x in out if int(x) not in anc]
    if other:
        return f"another ue_radiod.py runs (pids {other}): stop it first (its bitstream would be replaced under it)"
    for pat in cfg["busy_patterns"]:
        out = subprocess.run(["pgrep", "-f", pat], capture_output=True, text=True).stdout.split()
        pids = [int(x) for x in out if int(x) != me]
        if pids:
            return f"board busy: '{pat}' runs (pids {pids})"
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bit", default="/home/xilinx/ue_9a/ue_9a.bit")
    ap.add_argument("--config", default=None, help="JSON overriding DEFAULT_CFG keys")
    ap.add_argument("--bind", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=50120)
    ap.add_argument("--carrier-mhz", type=float, default=None, help="start carrier (bring-up, MTS); CONFIG / FREQ retune")
    ap.add_argument("--fe", action="store_true", help="front ends in use on purpose: gate -> PmodA pin 1")
    ap.add_argument("--fe-inv", type=int, default=0)
    ap.add_argument("--allow-test-mode", action="store_true", help="CONFIG test=1 accepted (NO_GATE / FORCE_GATE; B' only)")
    ap.add_argument("--no-tx", action="store_true", help="never enable TX (RX-only checks)")
    ap.add_argument("--int-ref", action="store_true", help="stay on the board's own 10 MHz (no GPSDO on J14)")
    ap.add_argument("--vop-ua", type=int, default=None)
    ap.add_argument("--rx-gain-max", type=float, default=None)
    ap.add_argument("--log", default=None)
    ap.add_argument("--reg-trace", default=None)
    ap.add_argument("--stats-s", type=float, default=10)
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--sim-emu-ctl", default=None)
    ap.add_argument("--sim-agent-active", action="store_true")
    ap.add_argument("--sim-fail", default=None, help="mixer | dsa | vop | mts | fifo | cap")
    ap.add_argument("--sim-hwh", default=None, help="--sim stands for this bitstream's .hwh (F-PUSCH cells if it has ue_ulgrant)")
    args = ap.parse_args()

    fmt = logging.Formatter("%(asctime)s.%(msecs)03dZ %(levelname).1s %(threadName)s: %(message)s", "%Y-%m-%dT%H:%M:%S")
    fmt.converter = time.gmtime
    hs = [logging.StreamHandler(sys.stderr)]
    if args.log:
        hs.append(logging.FileHandler(args.log))
    for h in hs:
        h.setFormatter(fmt)
        log.addHandler(h)
    log.setLevel(logging.INFO)

    cfg = json.loads(json.dumps(DEFAULT_CFG))
    if args.config:
        with open(args.config) as f:
            cfg.update(json.load(f))
    cfg["u9"] = dict(DEFAULT_CFG["u9"], **cfg.get("u9", {}))     # a config file may name only some u9 keys
    if args.carrier_mhz:
        cfg["carrier_mhz"] = args.carrier_mhz
    if args.vop_ua:
        cfg["vop_ua"] = args.vop_ua

    log.info("ue_radiod start (pid %d, %s): args %s", os.getpid(), "SIM" if args.sim else "board", vars(args))
    if args.fe and args.allow_test_mode:
        log.error("refused: --allow-test-mode with --fe (FORCE_GATE would key the PA on a host's command; test mode is B' only, front ends off)")
        return 3
    if not args.sim and os.geteuid() != 0:
        log.error("refused: run as root (PYNQ overlay / RFDC / LMK)")
        return 3
    busy = board_busy(cfg, args)
    if busy:
        log.error("refused: %s", busy)
        return 4

    trace = Trace(args.reg_trace)
    hw = SimHw(args, trace) if args.sim else RealHw(args, trace)
    radio = Radio(hw, cfg, args)
    srv = Server(radio, args)

    def on_sig(sig, frm):
        log.info("signal %d: shutting down", sig)
        srv.stop_flag.set()
    signal.signal(signal.SIGTERM, on_sig)
    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGHUP, on_sig)

    rc = 0
    loaded = False
    try:
        radio.bring_up()
        loaded = True
        srv.serve()
    except Exception as e:
        log.exception("ue_radiod failed: %r", e)
        rc = 1
    finally:
        if radio.rf_clk_ok:
            try:
                radio.safe_state("exit")
            except Exception as e:
                log.error("safe state at exit failed: %r", e)
        if radio.ring is not None:                   # halt both ring cores, then free the CMA buffers + hand-over file
            try:
                radio.ring.free("exit")
            except Exception as e:
                log.error("ring halt / free at exit failed: %r", e)
        if radio.lmk_ext:
            try:
                hw.lmk().select(False)                 # back to the board's 10 MHz
                trace.ev("lmk_select", external=False, why="exit")
            except Exception as e:
                log.error("LMK back to internal failed: %r", e)
        log.info("ue_radiod end (rc %d)", rc)
        print("UE_RADIOD_END rc=%d" % rc, flush=True)
    return rc


if __name__ == "__main__":
    sys.exit(main())
