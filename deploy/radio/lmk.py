"""RFSoC 4x2 LMK04828 access beyond PYNQ's xrfclk (which only writes whole TICS files): single register writes and
register readback over /dev/spidev0.0 (the LMK; spi0.0 'ti,lmk04828'); and the switch between the board's own 10 MHz
(Si5395 -> CLKin1) and the external reference SMA J14 "CLK IN" (-> CLKin0). Sources: TI SNAS605AS (LMK04828 data
sheet) tables 41 (0x147), 63 (0x15F), 76 (0x16E), 81-83 (0x182-0x184); RFSoC 4x2 schematic sheet 16 (J14 -> C189 ->
pin 37 CLKin0; REF_CLK_10MHZ -> pins 34/35 CLKin1; LD2 -> SN74LVC1G125 -> RF_PLL_SDO while LMK_CSB is low).
PYNQ's default file LMK04828_245.76.txt: 0x147 = 0x1A (CLKin1 manual, both inputs to PLL1), CLKin0_R = CLKin1_R = 125,
PLL1_N = 2000: 10 MHz / 125 = 80 kHz = 160 MHz VCXO / 2000, so an external 10 MHz needs no other change.
External input level (J14: 49.9 ohm at the connector and 49.9 ohm after the coupling capacitor, ~25 ohm load; CLKin0
MOS type, single-ended, AC coupled: 0.35 .. 2.4 Vpp at the pin): a sine of about +3 .. +14 dBm."""
import ctypes, fcntl, os, time

SPI_IOC_MESSAGE_1 = 0x40206b00                     # _IOW('k', 0, struct spi_ioc_transfer[1]) (32 bytes)
REG_SEL, SEL_INTERNAL, SEL_EXTERNAL = 0x147, 0x1A, 0x0A
REG_LD2, LD2_DEFAULT, LD2_READBACK = 0x16E, 0x13, 0x3B   # PLL2_LD_MUX 2 (PLL2 DLD) / 7 (SPI readback), push-pull


class _Xfer(ctypes.Structure):
    _fields_ = [("tx_buf", ctypes.c_uint64), ("rx_buf", ctypes.c_uint64), ("len", ctypes.c_uint32), ("speed_hz", ctypes.c_uint32),
                ("delay_usecs", ctypes.c_uint16), ("bits_per_word", ctypes.c_uint8), ("cs_change", ctypes.c_uint8),
                ("tx_nbits", ctypes.c_uint8), ("rx_nbits", ctypes.c_uint8), ("word_delay_usecs", ctypes.c_uint8), ("pad", ctypes.c_uint8)]


class LMK:
    def __init__(self, dev="/dev/spidev0.0", speed=1_000_000):
        with open(f"/sys/bus/spi/devices/spi0.0/of_node/compatible", "rb") as f:
            assert b"lmk04828" in f.read(), "spi0.0 is not the LMK04828"
        self.fd = os.open(dev, os.O_RDWR); self.speed = speed

    def xfer(self, data):
        tx = (ctypes.c_uint8 * len(data))(*data); rx = (ctypes.c_uint8 * len(data))()
        t = _Xfer(tx_buf=ctypes.addressof(tx), rx_buf=ctypes.addressof(rx), len=len(data), speed_hz=self.speed, bits_per_word=8)
        fcntl.ioctl(self.fd, SPI_IOC_MESSAGE_1, t)
        return bytes(rx)

    def write(self, addr, val):
        self.xfer([(addr >> 8) & 0x1f, addr & 0xff, val & 0xff])

    def read(self, addr):
        """needs LD2 in SPI readback mode (status() switches it and back)"""
        return self.xfer([0x80 | ((addr >> 8) & 0x1f), addr & 0xff, 0])[2]

    def status(self):
        """PLL1 / PLL2 lock and the active clock input; LD2 (the 'PLL2' LED and the readback line) is restored after."""
        self.write(REG_LD2, LD2_READBACK)
        try:
            r182, r183, r184, r147 = self.read(0x182), self.read(0x183), self.read(0x184), self.read(0x147)
        finally:
            self.write(REG_LD2, LD2_DEFAULT)
        return dict(pll1_locked=r182 >> 1 & 1, pll1_lost_since_clear=r182 >> 2 & 1, pll2_ld_raw=r183,
                    active=["CLKin0 (J14 external)" for _ in [0] if r184 >> 3 & 1] + ["CLKin1 (board 10 MHz)" for _ in [0] if r184 >> 4 & 1] + ["CLKin2" for _ in [0] if r184 >> 5 & 1],
                    clkin_los=r184 & 0x3, reg_0x184=f"{r184:#04x}", reg_0x147=f"{r147:#04x}", input="external CLKin0 (J14)" if (r147 >> 4) & 7 == 0 else
                    "board 10 MHz CLKin1" if (r147 >> 4) & 7 == 1 else f"mode {(r147 >> 4) & 7}")

    def clear_pll1_lost(self):
        self.write(0x182, 0x01); self.write(0x182, 0x00)

    def select(self, external):
        self.write(REG_SEL, SEL_EXTERNAL if external else SEL_INTERNAL)

    def wait_pll1(self, timeout=15.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            s = self.status()
            if s["pll1_locked"]: s["seconds"] = round(time.time() - t0, 2); return s
            time.sleep(0.25)
        s = self.status(); s["seconds"] = None; return s
