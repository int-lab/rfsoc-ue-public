# User guide

One command, `ue20`, does everything: connect, airplane mode, settings, status. Always use `sudo`. Installation and the first start: [getting-started.md](getting-started.md).

## 1. Every day
| I want to | Command | Takes |
|---|---|---|
| connect | `sudo ue20 start` | ~2 min |
| airplane mode on (leave the network, transmitter off) | `sudo ue20 airplane on` | ~15 s |
| airplane mode off (connect again) | `sudo ue20 airplane off` | ~1.5 min |
| see what is going on | `sudo ue20 status` | - |
| stop everything, for example to use the board for something else | `sudo ue20 stop` | ~15 s |
| read all commands | `sudo ue20 help` | - |

- The airplane switch is **remembered**, also after a power-off. While it is on, `start` does not connect: use `airplane off`.
- **Faster airplane mode:** `sudo ue20 config set AIRPLANE_FAST yes`. Then "off" takes ~67 s.
- `status` shows the state, the IP address, the bandwidth and whether the fabric sends the uplink. The good answer is `READY` and `fabric armed (sends the uplink), the R5 sends the downlink jobs`.
- For the first seconds after `READY` it may say `the R5 has just taken over the downlink jobs`: also good.
- **How much it carries:** up to 200 Mbit/s down + 40 up at the same time (tested for 10 minutes). From about 275 + 40 on it loses the connection and comes back by itself in ~2 min. TCP at full speed both ways at once runs, but the uplink may get little. More: [results.md](results.md).
- To use the link, send traffic through the interface `oaitun_ue1`, for example `ping -I oaitun_ue1 <server>`.

**Change a setting:** one value with `sudo ue20 config set DNN internet` (this needs the settings file: on a new installation run `sudo ue20 config edit` once first). For the secrets type only `sudo ue20 config set KEY` or `sudo ue20 config set OPC`; it then asks for the value. Look with `sudo ue20 config show` (secrets hidden), check with `sudo ue20 config check`.
A change takes effect at the next connect: `sudo ue20 airplane on`, then `sudo ue20 airplane off`.

**Connect by itself after power-on:** `sudo ue20 boot on`; back: `sudo ue20 boot off`. READY about 4 minutes after the power comes on.
It needs the boot entry `r5f` as the default (it reserves memory for the small real-time processor). `install.sh` sets it. Without it the board starts, but the UE does not (`BOOT LABEL R5F?`).

**Switch the board off:** `sudo ue20 poweroff`. Wait until the display says `SHUTTING DOWN`, then 10 seconds more, then use the power switch. The UE says goodbye to the network and the SD card is safe.

## 2. The settings file
`/etc/ue20/ue20.conf`, readable only for root. Edit with `sudo ue20 config edit`, or one value with `sudo ue20 config set NAME VALUE`. A change takes effect at the next connect.

| Setting | Values | Meaning |
|---|---|---|
| `IMSI`, `MNC_DIGITS` | 14 or 15 digits; 2 or 3 | the SIM's number; length of the network code in it |
| `KEY`, `OPC` | 32 hexadecimal digits each | the SIM's secrets. Set them with `sudo ue20 config set KEY`: it asks for the value |
| `DNN` | name | data network name (APN) |
| `SST`, `SD` | 0 to 255; empty or 6 hexadecimal digits | slice |
| `PDU_TYPE` | `IPv4`, `IPv4v6` | type of the data session; IPv4 is tested |
| `BANDWIDTH_MHZ` | `auto`, `100`, `40` | `auto`: the UE starts with the bandwidth of the last cell and changes it by itself if the cell is another one (about 3 minutes once). A fixed value saves that. `40a` (40 MHz around 3700.02 MHz) is not tested |
| `BAND`, `FREQ_MHZ`, `K2` | `78`, `auto`, `2` | fixed in this version |
| `START_AT_BOOT` | `yes`, `no` | connect by itself after power-on |
| `SEARCH_MAX_MIN` | minutes, 0 = for ever | when to give up the search |
| `RECONNECT` | `yes`, `no` | connect again after a lost link, at most 5 times an hour |
| `AIRPLANE_FAST` | `yes`, `no` | shorter airplane mode: the radio daemon stays loaded |
| `WATCH` | `stop`, `log`, `off` | safety rules. `stop`: a real fault switches the transmitter off and starts again |
| `OLED` | `yes`, `no` | use the board's display |
| `LOG_LEVEL`, `DIAG` | `info`; `yes`, `no` | fixed; extra log files for debugging |
| `CPE`, `CPE_NET`, `CPE_DNS`, `CPE_DEVICES` | see section 5 | router mode |

The file holds the SIM's secret key in readable form. Delete it before you give the SD card away: `sudo rm -r /etc/ue20`.

## 3. The display
| Line 1 | Line 2 | Meaning |
|---|---|---|
| `5G STARTING` | address for ssh | loading, ~45 s |
| `SEARCHING 100MHz` | address for ssh | looking for the cell; the first search takes ~30 s |
| `5G ATTACHED` | the UE's IP | connected, full speed in ~30 s |
| `5G ON 100MHz` | the UE's IP | ready |
| `AIRPLANE MODE` | address for ssh | transmitter off |
| `5G OFF` | address for ssh | not started, or stopped |
| `SHUTTING DOWN` | `wait 10s, switch` | see "Switch the board off" |
| `5G ERROR` | the reason, now and then the address | section 4 |

## 4. If something is wrong
First look: `sudo ue20 status`. More: the files `/dev/shm/ue20/log` and `/dev/shm/ue20/last/` (gone after a reboot). After most errors the UE is off and stays off; repair, then `sudo ue20 start`.

| Display | Message contains | What to do |
|---|---|---|
| `KEY/OPC WRONG` | `the network refuses this SIM` | enter KEY and OPC again; compare with the core network |
| `IMSI REFUSED` | `the network refuses the registration` | the core does not know this IMSI, or the slice is wrong |
| `DNN/SLICE WRONG` | `no data session within`, `refuses the data session` | check DNN, SST, SD; allow them for this IMSI in the core |
| `NO 10 MHz REF` | `no 10-MHz reference at J14` | switch the reference on, check the cable |
| stays at `SEARCHING` | `the first search takes` | is the gNB on and on the right frequency ([network.md](network.md))? Antennas? It goes on searching. If all that is right: start the gNB again (1 bad start in 40) |
| `CELL LOST` | `the cell was lost` | it connects again by itself, 5 times an hour; after that `sudo ue20 start` |
| `CELL BANDWIDTH` | `the cell is` ... `MHz wide` | only 100 and 40 MHz are supported ([network.md](network.md)), or `BANDWIDTH_MHZ` is fixed to the other one: set `auto` |
| `BOOT LABEL R5F?` | `did not reserve the R5's memory` | `sudo bash install.sh boot` in the unpacked package, then reboot |
| `CPUs: POWER CYCL` | `of 4 CPUs came up` | switch the power off and on; a reboot is not enough |
| `BOARD IN USE` | `a test run from a PC` | a program of an earlier session was cut off: `sudo ue20 start --take-over` |
| `CHECK SETTINGS` | `settings NOT OK` | `sudo ue20 config check` names the line |
| `STOP RULE` | `stop rule` | a check failed. The UE starts again by itself, twice an hour; the third time it stays off. Keep the folders `/dev/shm/ue20/fault1` and `fault2` and open an issue. Too much traffic is no fault, it is only written down |
| `REBOOT NEEDED` | `does not come back` | wait 2 minutes, look at `dmesg`, then switch the power off and on |
| `WRONG BITSTREAM`, `RADIO DAEMON`, `R5 FAULT` | `wrong bitstream`, `radio daemon`, `R5` | once more `sudo ue20 stop`, `sudo ue20 start`; then keep the log |
| `R5 FAULT` | `the R5 cannot start: restart the board` | `sudo reboot`. Seen once in our tests; a new start of the UE alone does not help |
| - | `airplane mode is on, not connecting` | `sudo ue20 airplane off` |
| - | `another ue20 command is at work` | wait until it has finished |

## 5. Optional: the board as a router (off by default)
A PC plugged into the board's network port gets an address by itself and reaches the internet through the UE.

1. Switch it on: `sudo ue20 config set CPE on`. It starts with the next connect (airplane mode on, then off).
2. Plug the PC into the board's network port. The board first listens for ~9 s. If another network is on the cable (a DHCP server, a router, a switch that announces itself, more machines than `CPE_DEVICES`), **the port stays an ordinary port**, so it cannot disturb that network.
3. `sudo ue20 status` shows a line `router`: `ROUTER 192.168.50.1 ... internet through the UE`, or `REFUSED` with the reason.

- Log in from the PC: `ssh xilinx@192.168.50.1`. The board's old address is gone while it is a router.
- From the mobile side only answers come through, and ping to the UE. IPv4 only.
- Back: `sudo ue20 config set CPE off` (next connect). Or plug in a normal network: the port is an ordinary one again within ~30 s.
- **Experimental in this version: use it only up to about 100 Mbit/s down and 40 up.** There is no speed limit inside, and an ordinary large download runs as fast as it can: that can make the UE connect again (~2 min without a connection).
- Tested: 100 down + 40 up at the same time for 60 s with 0 packets lost. More is too much for the board's processor: 150 + 40, 200 + 40 and a full-speed TCP download made `ue20` start the UE again. On a cable with another DHCP server the port stayed an ordinary one, as it should.

### Measuring the speed on the board
The UE's real-time work runs on CPUs 1 to 3. A test program on the board itself, such as `iperf3` (not part of the package), must stay on **CPU 0** and needs a larger UDP receive buffer, otherwise it competes with the UE and drops packets that the radio delivered:
```
sudo sh -c 'echo 4194304 > /proc/sys/net/core/rmem_default'      # 4 MB; the default (212992) holds only ~9 ms at 200 Mbit/s
taskset -c 0 iperf3 -c <server> --bind-dev oaitun_ue1 -R -u -b 200M -l 1200 -t 60     # downlink; without -R: uplink
```
`--bind-dev oaitun_ue1` needs root (`sudo`). Set the buffer back afterwards (`212992`) or reboot. Drops by a full receive buffer show as `RcvbufErrors` in `/proc/net/snmp`: they are the test program's, not the UE's.
With this, our board kept 200 Mbit/s down and 40 Mbit/s up at the same time for 60 s without a lost packet (see [results.md](results.md)).

## 6. Update, go back, remove
- New version: `sudo ue20 stop`, unpack the new package, `sudo bash install.sh radio`, `sudo bash install.sh ue20`.
- Back to the version before: `sudo ue20 stop`, then `sudo bash /opt/ue20.prev/ue20 install`; the folder before is `/home/xilinx/ue_20a.prev`.
- Remove everything: `sudo ue20 stop`, then `sudo bash install.sh undo` in the unpacked package, then reboot. Add `--settings` to delete the settings file too.

## 7. Exit codes of `ue20`
0 done / ready, 1 wrong use or settings, 3 another `ue20` command runs, 4 refused (nothing changed), 5 failed (everything taken down), 9 a step does not come back (look at `dmesg`, then
switch the power off and on), 10 running but not ready yet, 11 off, 12 stopped by an error. `sudo ue20 help` lists all commands.
