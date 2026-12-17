"""Multi-tile synchronisation of the RF data converters with AMD's own driver functions. PYNQ 4.0's converter library (libxrfdc.so, the rfdc driver of
embeddedsw xilinx-v2020.2) contains them, but PYNQ's Python wrapper does not show them. PYNQ is not modified: this module declares the functions and two
structures in its own cffi interface, opens the same library file and passes PYNQ's converter instance by address.

The structure sizes (108 and 268 bytes) are checked at import. Sequence: init -> SYSREF capture on -> DAC sync -> ADC sync -> SYSREF capture off (as in Strath-SDR's
rfsoc_mts for the RFSoC 4x2).

Use (after the converters run and their clock is locked, before data):  m = Mts(rf); r = m.sync()        # rf = PYNQ's RFdc"""
import os, time
import cffi
import xrfdc

_ffi = cffi.FFI()
_ffi.cdef("""
typedef unsigned int u32;
typedef struct XRFdc_opaque XRFdc;          /* PYNQ's instance, passed by address only */
typedef struct {
    u32 RefTile; u32 IsPLL; int Target[4]; int Scan_Mode; int DTC_Code[4];
    int Num_Windows[4]; int Max_Gap[4]; int Min_Gap[4]; int Max_Overlap[4];
} XRFdc_MTS_DTC_Settings;
typedef struct {
    u32 RefTile; u32 Tiles; int Target_Latency; int Offset[4]; int Latency[4]; int Marker_Delay; int SysRef_Enable;
    XRFdc_MTS_DTC_Settings DTC_Set_PLL; XRFdc_MTS_DTC_Settings DTC_Set_T1;
} XRFdc_MultiConverter_Sync_Config;
void XRFdc_MultiConverter_Init(XRFdc_MultiConverter_Sync_Config *ConfigPtr, int *PLL_CodesPtr, int *T1_CodesPtr);
u32 XRFdc_MultiConverter_Sync(XRFdc *InstancePtr, u32 Type, XRFdc_MultiConverter_Sync_Config *ConfigPtr);
u32 XRFdc_MTS_Sysref_Config(XRFdc *InstancePtr, XRFdc_MultiConverter_Sync_Config *DACSyncConfigPtr,
                            XRFdc_MultiConverter_Sync_Config *ADCSyncConfigPtr, u32 SysRefEnable);
u32 XRFdc_GetMTSEnable(XRFdc *InstancePtr, u32 Type, u32 Tile_Id, u32 *EnablePtr);
""")
assert _ffi.sizeof("XRFdc_MTS_DTC_Settings") == 108 and _ffi.sizeof("XRFdc_MultiConverter_Sync_Config") == 268, \
    "struct layout differs from PYNQ 4.0's libxrfdc (v2020.2): re-read it with gdb before using MTS"
LIB = os.path.join(os.path.dirname(xrfdc.__file__), "libxrfdc.so")
_lib = _ffi.dlopen(LIB)

ADC_TILE, DAC_TILE = 0, 1                       # xrfdc.h v2020.2
STATUS = {1: "NOT_SUPPORTED", 2: "TIMEOUT", 4: "MARKER_RUN", 8: "MARKER_MISM", 16: "DELAY_OVER", 64: "IP_NOT_READY",
          128: "DTC_INVALID", 512: "NOT_ENABLED", 2048: "SYSREF_GATE_ERROR"}   # xrfdc_mts.h v2020.2 (0 = OK)
NOT_ENABLED = 512


def decode(code):
    """'OK' or the set bits by name (the driver ORs per-tile results)."""
    return "OK" if code == 0 else "|".join(n for b, n in STATUS.items() if code & b) or f"0x{code:x}"


def _instance(rfdc):
    """PYNQ's XRFdc instance (allocated by PYNQ's own FFI) as a pointer of this FFI."""
    return _ffi.cast("XRFdc *", int(xrfdc._ffi.cast("uintptr_t", rfdc._instance)))


class Mts:
    """Multi-tile sync for one RF data converter. DAC tiles 0 (228, antenna 1) and 2 (230, antenna 0), reference tile 2
    (its PLL feeds the others); ADC tile 2 (both receive channels), reference tile 2."""

    # the scan finds two valid windows for the DAC tiles and picks either (DAC0 14 / DAC2 51 / PLL 67 in ~70 % of loads,
    # 9 / 79 / 57 otherwise); the two states differ by exactly one 4915.2 MHz sample between the antennas. Passing these
    # codes switches the driver to its "reload" mode (it picks the window nearest each code): one state, every load.
    # Latency targets: the driver adds whole FIFO words (40 samples, rounded) to reach the target. An ODD number of
    # words swaps I and Q in the complex-to-real DAC FIFO (I and Q alternate in it): the output spectrum is mirrored on
    # both antennas. Hence +2 words: 480 / 360. sync() checks the parity.
    O13D_DAC_TARGET, O13D_ADC_TARGET = 480, 360
    O13D_DAC_DTC = dict(pll=(0, 0, 67, 0), t1=(14, 0, 51, 0))
    O13D_ADC_DTC = dict(pll=(0, 0, 63, 0), t1=(0, 0, 48, 0))

    def __init__(self, rfdc, dac_tiles=0b0101, adc_tiles=0b0100, dac_ref=2, adc_ref=2, dac_target=-1, adc_target=-1,
                 dac_dtc=None, adc_dtc=None, log=print):
        """Targets (PG269 "Deterministic Multi-Tile Synchronization API Use"): -1 = align to the largest latency measured
        in this run (may differ between starts); for deterministic latency, run once with -1 and then pass the
        returned latency + margin: DAC + 16 samples, ADC + a multiple of FIFO read words x decimation (here 40)."""
        self.rfdc, self.inst, self.log = rfdc, _instance(rfdc), log
        self.dac = self._config(dac_tiles, dac_ref, dac_target, dac_dtc)
        self.adc = self._config(adc_tiles, adc_ref, adc_target, adc_dtc)

    @staticmethod
    def _config(tiles, ref, target=-1, dtc=None):
        c = _ffi.new("XRFdc_MultiConverter_Sync_Config *")
        if dtc:                                     # reload mode: the scan picks the window nearest these codes
            Mts._codes = (_ffi.new("int[4]", list(dtc["pll"])), _ffi.new("int[4]", list(dtc["t1"])))   # keep alive
            _lib.XRFdc_MultiConverter_Init(c, Mts._codes[0], Mts._codes[1])
        else:
            _lib.XRFdc_MultiConverter_Init(c, _ffi.NULL, _ffi.NULL)     # defaults: Target_Latency -1, Marker_Delay 15, ...
        c.RefTile, c.Tiles, c.Target_Latency = ref, tiles, target
        return c

    def enabled(self):
        """{('DAC', 0): 0/1, ...}: whether each tile of the two groups is built with MTS (reads one register)."""
        out = {}
        for name, typ, c in (("DAC", DAC_TILE, self.dac), ("ADC", ADC_TILE, self.adc)):
            for t in range(4):
                if c.Tiles & (1 << t):
                    en = _ffi.new("u32 *")
                    st = _lib.XRFdc_GetMTSEnable(self.inst, typ, t, en)
                    out[(name, t)] = int(en[0]) if st == 0 else f"status {st}"
        return out

    def probe(self):
        """Bitstreams without MTS only: XRFdc_MultiConverter_Sync checks every tile first (tile state, the MTS delay
        aligner register, block enabled; reads only) and returns before writing anything when MTS is not built in."""
        en = self.enabled()
        assert not any(v == 1 for v in en.values()), f"probe() is for bitstreams WITHOUT MTS; this one has it: {en}"
        return dict(enabled=en, dac=int(_lib.XRFdc_MultiConverter_Sync(self.inst, DAC_TILE, self.dac)),
                    adc=int(_lib.XRFdc_MultiConverter_Sync(self.inst, ADC_TILE, self.adc)))

    def sync(self, settle=0.1):
        """The full sync. Returns status codes and, per synced tile, latency / offset / DTC codes."""
        en = self.enabled()
        assert all(v == 1 for v in en.values()), f"tiles not built for MTS: {en}"
        _lib.XRFdc_MTS_Sysref_Config(self.inst, self.dac, self.adc, 1)          # SYSREF capture on
        time.sleep(settle)
        sd = int(_lib.XRFdc_MultiConverter_Sync(self.inst, DAC_TILE, self.dac))
        sa = int(_lib.XRFdc_MultiConverter_Sync(self.inst, ADC_TILE, self.adc))
        time.sleep(settle)
        _lib.XRFdc_MTS_Sysref_Config(self.inst, self.dac, self.adc, 0)          # off: no more SYSREF-driven updates
        r = dict(dac_status=sd, adc_status=sa, dac=decode(sd), adc=decode(sa), tiles=self.report())
        r["odd_offsets"] = [k for k, v in r["tiles"].items() if v["offset"] % 2]   # must stay empty (I/Q swap, see above)
        self.log("MTS", r["dac"], r["adc"], r["tiles"])
        return r

    def sync_nco(self, dac_blocks, adc_blocks=(), settle=0.1):
        """Restart the mixers (NCOs) of the given (tile, block) pairs together on one SYSREF edge, after sync(): the FIFO
        sync fixes each tile's delay, but each mixer otherwise starts at whatever phase it had when the driver set it
        (one block after the other), so the carrier phase between the antennas would change at every load. As Strath-
        SDR's rfsoc_mts `_sync_nco_dac/_adc`: keep the current mixer settings, event source SYSREF, ResetNCOPhase, then
        one SYSREF capture window. Any later mixer change with an immediate event (set_carrier) undoes this."""
        X = xrfdc
        _lib.XRFdc_MTS_Sysref_Config(self.inst, self.dac, self.adc, 0)
        for tiles, pairs in ((self.rfdc.dac_tiles, dac_blocks), (self.rfdc.adc_tiles, adc_blocks)):
            for t, b in pairs:
                blk = tiles[t].blocks[b]
                ms = dict(blk.MixerSettings); ms["EventSource"] = X.EVNT_SRC_SYSREF
                blk.MixerSettings = ms
                blk.ResetNCOPhase()
        _lib.XRFdc_MTS_Sysref_Config(self.inst, self.dac, self.adc, 1)          # the next SYSREF edge applies both
        time.sleep(settle)
        _lib.XRFdc_MTS_Sysref_Config(self.inst, self.dac, self.adc, 0)

    def report(self):
        out = {}
        for name, c in (("DAC", self.dac), ("ADC", self.adc)):
            for t in range(4):
                if c.Tiles & (1 << t):
                    out[f"{name}{t}"] = dict(latency=c.Latency[t], offset=c.Offset[t], dtc_t1=c.DTC_Set_T1.DTC_Code[t],
                                             dtc_pll=c.DTC_Set_PLL.DTC_Code[t], windows_t1=c.DTC_Set_T1.Num_Windows[t])
        return out
