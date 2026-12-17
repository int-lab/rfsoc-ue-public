# Radio daemon

The daemon `ue_radiod.py` loads the bitstream, sets the clocks and the RF data converters, allocates the shared-memory rings and starts the fabric. It is plain Python and needs no
build, so its source is kept in one place only, where it is installed from: [../../deploy/radio/](../../deploy/radio/).

| File there | Content |
|---|---|
| `ue_radiod.py` | the daemon |
| `ring_v20.py` | the shared-memory rings. With the Cortex-R5 in use, `ue20` installs the version in `deploy/ue20_pkg/r5/` |
| `fp_p10.py` | loads the tables of the uplink-grant core |
| `ue_9a_regs.py`, `ue_u4_regs.py` | register addresses of the HLS cores. They must fit the bitstream: after a change of a core's registers, take the new offsets from the generated `x<core>_hw.h` |
| `u9_hwh.py` | checks these tables against the `.hwh` file of the bitstream |
| `lmk.py`, `oru_mts.py` | clock chip and multi-tile synchronisation |
| `u9ctl.py` | command line of the running daemon |
