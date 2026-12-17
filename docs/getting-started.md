# Getting started: from an empty SD card to READY

| Step | Time | Afterwards |
|---|---|---|
| 1. collect the parts, [gNB and core](network.md) ready | | |
| 2. write the SD card | 10 to 20 min + the download (8.4 GB) | |
| 3. first power-on and login | 5 min | |
| 4. wiring | 5 min | |
| 5. copy the package | 2 min | |
| 6. check and install | 2 min | **reboot** |
| 7. SIM values | 2 min | |
| 8. first start | 2 to 3 min | READY |

The times of steps 2 to 6 are estimates; step 8 is measured.

**This install script has been tested on a PC with copies of a board's files, not yet on a new SD card.** Please open an issue if a step looks different for you.

## 1. What you need
| | |
|---|---|
| Board | Real Digital **RFSoC 4x2** (AMD XCZU48DR) with its power supply |
| Micro SD card | 16 GB or more, and a card reader. Use an extra card: your old one stays as it is and is the quickest way back |
| Image | **PYNQ v4.0.0 for the RFSoC 4x2, exactly this version.** Others are not tested |
| Reference | **10 MHz**, sine, about +3 to +14 dBm, for example from a GPS-disciplined oscillator. Without it the UE does not start |
| Antennas | two antennas for 3.7 GHz with SMA cables, or cables with attenuators to the radio unit |
| Network | an Ethernet cable from the board to a network with a DHCP server and internet access (for ssh and for the time of day) |
| gNB and core | a 5G standalone cell as in [network.md](network.md), with a subscriber for your test SIM |

There is no SIM card. The SIM is three values that you type into a settings file: IMSI, key K and OPc. They must be the same as in your core network.

## 2. Write the SD card
On a Linux PC:
```
wget https://download.amd.com/opendownload/pynq/RFSoC4x2-4.0.0.zip
```
The file is linked from https://www.pynq.io (boards). It holds one image, `RFSoC4x2-4.0.0.img` (8.4 GB).

Find the name of the card. Run this command **before and after** you plug the card in:
```
lsblk -o NAME,SIZE,MODEL,TRAN,MOUNTPOINTS
```
The line that is new is the card, for example `sdX` with about the size of the card. (In a built-in reader it is called `mmcblk0`.)

> **Warning: the next command erases the device without asking.** With the wrong name you lose the disk of your PC. Compare the size, and make sure that none of its lines is mounted
> at `/` or `/home`. If you are not sure, use a graphical program such as balenaEtcher: it hides the PC's own disks.

Replace `sdX` by the name you found (the whole device, without a number at the end):
```
sudo umount /dev/sdX?*
unzip -p RFSoC4x2-4.0.0.zip | sudo dd of=/dev/sdX bs=4M status=progress conv=fsync
sync
```
Expected at the end: `8396996608 bytes (8.4 GB, ...) copied`. `umount` may say `not mounted`: that is fine. Then take the card out.

On Windows or macOS: write the image with balenaEtcher.

## 3. First power-on and login
1. Board off. Put the card in, set the boot switch to **SD**, plug in the Ethernet cable, then switch the power on.
2. Wait about 2 minutes. The green DONE light comes on, the four white lights flash, and the display shows `RFSoC-PYNQ` and the version, later the network address.
3. Log in from your PC. Use the address on the display, or the one that your DHCP server gave to the board:
```
ssh xilinx@<address of the board>
```
   User and password are PYNQ's standard login: see https://www.rfsoc-pynq.io/rfsoc_4x2_getting_started.html. Change the password (`passwd`) if others can reach the board.
   - No address? With a USB cable between the board's USB 3.0 device port and your PC the board is `192.168.3.1`. PYNQ also gives every board the fixed address `192.168.2.99` on the Ethernet port.
   - `REMOTE HOST IDENTIFICATION HAS CHANGED`: normal if you used this board with another card before. `ssh-keygen -R <address of the board>`, then log in again.
4. Check the version and the processors, on the board:
```
cat /boot/REVISION
uname -r
nproc
date
```
Expected:
```
Release 4.0.0 (Verona) 2026_09_25 1119dfb
...
6.12.40-xilinx-...
4
<the right day and time, in UTC>
```
If `nproc` says less than 4: `sudo poweroff`, wait 10 seconds, switch the power **off and on**. A reboot is not enough.

## 4. Wiring
Switch the board off first: `sudo poweroff`, wait 10 seconds, then the power switch.

| Connector on the board | What to connect |
|---|---|
| **DAC_A** | transmit antenna |
| **ADC_A** | receive antenna |
| **J14 (CLK IN)** | 10 MHz reference, switched on |
| J7 (PPS) | nothing is needed. One pulse per second was connected in our tests; the software does not use it |
| J13 (SYNC IN) | **nothing, ever** |
| Ethernet (RJ45) | your network |

The QSFP port is not used. The transmit output has no filter and no amplifier: use a shielded room, or cables with attenuators, or a licence for the frequency.
Never connect the output directly to a radio unit or a measuring instrument without an attenuator.

Then switch the power on, wait 2 minutes and log in again.

## 5. Copy the package
Download `rfsoc-ue-2.0-deploy.zip` (17 MB) and `SHA256SUMS` from the releases page. On your PC, in the folder of the download:
```
sha256sum -c --ignore-missing SHA256SUMS
scp rfsoc-ue-2.0-deploy.zip xilinx@<address of the board>:
```
Expected: `rfsoc-ue-2.0-deploy.zip: OK`. On the board:
```
python3 -m zipfile -e rfsoc-ue-2.0-deploy.zip .
cd rfsoc-ue-2.0-deploy
```
No output means it worked.

## 6. Check and install
```
sudo bash install.sh --check
```
This only reads. Expected on a new card:
```
the board:
  ok    processor aarch64
  ok    image: PYNQ Release 4.0.0 (Verona) 2026_09_25 1119dfb
  ok    kernel 6.12.40-xilinx-...
  ok    4 CPUs
  ok    device tree: the one of the tested image
what the image must bring:
  ok    device-tree overlays
  ok    R5 remoteproc driver
  ok    module tun
  ok    clock chip LMK04828 on spi0.0
  ok    Python: pynq, xrfdc, xrfclk, cffi
  ok    display library
  ok    ... MB free on the card
  ok    ... MB free in /dev/shm
the package:
  ok    complete, all checksums right
installed so far:
  note  boot entry r5f: not yet (step boot)
  note  /home/xilinx/ue_20a: not yet (step radio)
  note  ue20: not yet (step ue20)
  note  this boot has not reserved the R5's memory: reboot after the step boot
RESULT: ready to install
```
A line with `NO` says what is missing; then the next command refuses. Install:
```
sudo bash install.sh --install
```
It runs the check again and then prints:
```
/tmp/tmp.xxxxxxxxxx: 66121 bytes, 3 regions added
the R5's memory regions are in /tmp/tmp.xxxxxxxxxx
install: boot entry r5f is the default now (the old file: /boot/extlinux/extlinux.conf.stock). In force after a reboot. Do not switch the power off within the next 10 seconds.
install: bitstream and radio daemon are in /home/xilinx/ue_20a
installed in /opt/ue20 (the one before: none (first installation)). Connect at power-on: no. Settings: none yet -> ue20 config edit

install: done. Next: sudo reboot; then sudo ue20 config edit; then sudo ue20 start
```
**Reboot:**
```
sudo reboot
```
Wait about 2 minutes, log in again and look:
```
cd rfsoc-ue-2.0-deploy
sudo bash install.sh --check
```
Now the last part says:
```
installed so far:
  ok    boot entry r5f is there and the default
  ok    /home/xilinx/ue_20a is there and complete
  ok    ue20: rfsoc-ue 2.0, bitstream ue_20bc, K2 2
  ok    this boot has reserved the R5's memory
RESULT: ready to install
```

### What the installation changes
- **boot**: a second boot entry, `r5f`, which becomes the default. It is the normal Linux of the image with a device tree that keeps three small memory regions (1.75 MB) free for the
  real-time cores. It is made from your board's own `/boot/system.dtb`. The old boot file stays as `/boot/extlinux/extlinux.conf.stock`.
- **radio**: the folder `/home/xilinx/ue_20a` with the bitstream and the radio daemon.
- **ue20**: the folder `/opt/ue20` and the command `ue20`. It does not start by itself.

No packages are installed and no system settings are changed. You can also run one step alone: `sudo bash install.sh boot`, `radio` or `ue20`.

### The way back
```
sudo ue20 stop
sudo bash install.sh --undo
sudo reboot
```
The settings file with the SIM's key stays in `/etc/ue20`; `sudo bash install.sh --undo --settings` removes it too.

**If the board does not start any more:** switch it off, put the card into a PC and open `extlinux/extlinux.conf` on the small partition. Change the first line to `default pynq`. Or use your old card.

## 7. SIM values
```
sudo ue20 config edit
```
An editor (nano) opens. Change these lines, save with Ctrl-O and Enter, leave with Ctrl-X:

| Setting | What to enter |
|---|---|
| `IMSI` | the SIM's number, 14 or 15 digits. The first 5 or 6 digits must be the network code of your cell (`MNC_DIGITS` 2 or 3) |
| `KEY` | the secret key K, 32 hexadecimal digits |
| `OPC` | the OPc (not the OP), 32 hexadecimal digits |
| `DNN` | the data network name (APN), for example `internet` |
| `SST`, `SD` | the slice: normally `1` and empty |

Leave the rest as it is. Expected:
```
saved. It takes effect at the next connect (ue20 airplane on, then off).
connect at power-on: no
```
If it says `NOT saved`, the lines below name the setting and the reason. The example's zeros are refused.

Check without changing anything: `sudo ue20 start --dry`. Expected: `checks (read-only): OK` and the plan.

## 8. First start
The gNB must be on the air. Then:
```
sudo ue20 start
```
| After about | Expected line (the time in front is UTC) |
|---|---|
| 0 s | `ue20: STATE STARTING 100 MHz` |
| 45 s | `ue20: radio daemon up (ue_20bc, 100 MHz)`, then `ue20: R5 up` |
| 50 s | `ue20: WARNING no start tables for 100 MHz yet ...`: **normal at the first start.** The UE learns now how your gNB grants uplink slots and keeps that for the next start |
| 50 s | `ue20: STATE SEARCHING 100 MHz: the first search takes ~30 s` |
| 100 to 130 s | `ue20: READY <IP address> 100 MHz: the fabric sends the uplink, the R5 the downlink jobs; ...` |

In between, the UE is attached but not yet at full speed: `sudo ue20 status` and the display show `ATTACHED` for about 30 s; `ue20 start` itself prints only the `READY` line.

In the first minutes after a power-on it starts later: it waits until PYNQ's own start script has finished.
If the command ends with `not ready after 240 s, it goes on in the background`, it is still searching: `sudo ue20 status`.

Check the connection:
```
sudo ue20 status
ping -c 5 -I oaitun_ue1 <a server behind your core network>
```
Expected: the first line `state      READY ...`, and `fast path  fabric armed (sends the uplink), the R5 sends the downlink jobs`. The ping takes about 20 ms. The display shows `5G ON 100MHz` and the
UE's address. All traffic must go through the interface `oaitun_ue1`.

Leave the network: `sudo ue20 stop` (15 s). Expected: `the transmitter is off (confirmed by ...)` and `STATE OFF`.

Switch the board off: `sudo ue20 poweroff`, wait until the display says `SHUTTING DOWN` and 10 seconds more, then the power switch.

If it does not get this far: [user-guide.md](user-guide.md), section "If something is wrong".
To measure the speed with a test program on the board itself, see [user-guide.md](user-guide.md), section "Measuring the speed on the board".
