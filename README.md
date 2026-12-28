# fpv-fhss: an FHSS video link on libdevourer

`src/fpv.cpp` is one program built on libdevourer for an RTL8812AU (Jaguar1) adapter. It finds an ASUS USB-AC56 (0b05:17d2) or a plain Realtek RTL8812AU (0bda:8812) on its own; `--vid/--pid` pick another one.

- **`fpv air`** (drone) reads UDP datagrams, such as H.265 RTP from a GStreamer camera pipeline, on `--udp-port`. It sends each datagram as one 802.11 frame and changes channel every `--slot-ms`.
- **`fpv ground`** finds the air side's hop clock, then changes channel in step with it. It forwards each payload as UDP to `--udp-out`.

## Repository layout
| Path | What |
|---|---|
| `src/fpv.cpp` | the program (`fpv air` / `fpv ground`) |
| `src/fpv_ssh.cpp` | fpv + a two-way IP link over the radio, for ssh to the drone |
| `src/fpv_ssh_telem.cpp` | fpv_ssh + two-way telemetry: air serial port <-> ground UDP |
| `src/fpv_ssh_telem_swarm.cpp` | several drones (default 3) on one ground with 2 adapters (2.4 + 5 GHz), drones take turns |
| `src/fpv_ssh_telem_multi.cpp` | fpv_ssh_telem over 2 adapters per side (2.4 + 5 GHz), every packet duplicated |
| `src/fpv_ssh_multi.cpp` | fpv_ssh for 1 ground host with 2 adapters and 2 drones |
| `devourer/` | OpenIPC devourer (git submodule, libdevourer) |
| `config/udev/` | udev rule for the adapters (no sudo) |
| `config/modprobe/` | kernel-driver blacklist |
| `config/systemd/` | boot services: `fpv@air` / `fpv@ground` (template), `fpv-camera` (Radxa), `rkaiq_3A` (Radxa MIPI camera) |
| `config/fpv/` | `air.conf`, `ground.conf` (fpv_ssh_telem), `air-telem-multi.conf`, `ground-telem-multi.conf` (fpv_ssh_telem_multi): program and options for the `fpv@` service |
| `tools/trace_analyze.py` | analyse `--trace` runs |
| `traces/` | bench traces (`runN_air.csv`, `runN_ground.csv`) |
| `docs/BENCH.md` | results of every run and what we learned |
| `docs/ROADMAP.md` | next enhancements |
| `docs/MESH.md` | design of the drone mesh (drones linked to each other and to the ground), not coded yet |
| `notes/` | personal command notes |

## Install
Same steps on the drone and on the ground (Debian / Ubuntu / Radxa OS).

**0. Packages**
```
sudo apt install git cmake g++ pkg-config libusb-1.0-0-dev
# video tools (camera / player), optional:
sudo apt install gstreamer1.0-tools gstreamer1.0-plugins-good gstreamer1.0-plugins-bad gstreamer1.0-libav
```
You need a C++20 compiler (g++ 10 or newer).

**1. Clone with the devourer submodule**
```
git clone git@github.com:amtcvx/ia-rep.git
cd ia-rep
git submodule update --init devourer
```
Only the `devourer` submodule is needed. devourer's own `reference/` submodules (vendor driver copies, not used by the build) use HTTPS and fail when port 443 is blocked, so don't clone with `--recursive`. On a host without a GitHub SSH key (e.g. the Radxa), clone over HTTPS and run `git config submodule.devourer.url https://github.com/OpenIPC/devourer.git` before the `submodule update`.

**2. Build libdevourer.a for Jaguar1 (RTL8812AU) only**
```
cd devourer
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DDEVOURER_8814=OFF \
  -DDEVOURER_JAGUAR2_8822B=OFF -DDEVOURER_JAGUAR2_8821C=OFF \
  -DDEVOURER_JAGUAR3_8822C=OFF -DDEVOURER_JAGUAR3_8822E=OFF \
  -DDEVOURER_8733B=OFF -DDEVOURER_KESTREL_8852B=OFF -DDEVOURER_KESTREL_8852C=OFF
cmake --build build --target devourer -j
cd ..
```

**3. Build the fpv programs**
```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DDEVOURER_LIB=$PWD/devourer/build/libdevourer.a
cmake --build build -j
```
Leaving out `-DDEVOURER_LIB` also works: CMake then builds a Jaguar1-only library from the submodule itself. This makes six binaries in `build/`:

| binary | adapters per side | what it carries | section |
|---|---|---|---|
| `fpv` | 1 | video | [Run](#run) |
| `fpv_ssh` | 1 | video + IP (ssh) | [fpv_ssh](#ssh-to-the-drone-over-the-link-fpv_ssh) |
| `fpv_ssh_telem` | 1 | video + IP + telemetry (serial <-> UDP 4242/4243) | [fpv_ssh_telem](#telemetry-over-the-link-fpv_ssh_telem) |
| `fpv_ssh_telem_multi` | 2 (2.4 + 5 GHz) | same as fpv_ssh_telem, every packet on both bands | [fpv_ssh_telem_multi](#two-bands-at-once-fpv_ssh_telem_multi) |
| `fpv_ssh_telem_swarm` | 2 (2.4 + 5 GHz) on the ground and on each drone | several drones (default 3) on one ground, video + IP + telemetry each | [fpv_ssh_telem_swarm](#several-drones-one-ground-fpv_ssh_telem_swarm) |
| `fpv_ssh_multi` | ground 2, each drone 1 | two drones, video + IP each | [fpv_ssh_multi](#two-drones-one-ground-with-two-adapters-fpv_ssh_multi) |

The same program must run on both sides (`air` on the drone, `ground` on the ground).

**4. USB access** (ASUS USB-AC56 and RTL8812AU)
```
sudo cp config/udev/99-fpv-rtl8812au.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger   # then replug
```
If a kernel driver holds the adapter (`lsusb -t` shows `Driver=...`), blacklist it: `sudo cp config/modprobe/no-8812au.conf /etc/modprobe.d/` and reboot. The udev rule is enough for `fpv`; the `fpv_ssh*` programs create a TUN interface (and open the serial port), so run them with `sudo`.

**5. Install the binaries and the service** (optional, to start at boot)
```
sudo install -m 755 build/fpv build/fpv_ssh build/fpv_ssh_telem build/fpv_ssh_multi build/fpv_ssh_telem_multi build/fpv_ssh_telem_swarm /usr/local/bin/
sudo install -d /etc/fpv
sudo install -m 644 config/systemd/fpv@.service /etc/systemd/system/
# pick ONE config per host:
sudo install -m 644 config/fpv/air.conf /etc/fpv/air.conf                      # drone, fpv_ssh_telem
sudo install -m 644 config/fpv/air-telem-multi.conf /etc/fpv/air.conf          # drone, fpv_ssh_telem_multi
sudo install -m 644 config/fpv/ground.conf /etc/fpv/ground.conf                # ground, fpv_ssh_telem
sudo install -m 644 config/fpv/ground-telem-multi.conf /etc/fpv/ground.conf    # ground, fpv_ssh_telem_multi
sudo install -m 644 config/fpv/air-swarm.conf /etc/fpv/air.conf                # drone, fpv_ssh_telem_swarm (set --drone)
sudo install -m 644 config/fpv/ground-swarm.conf /etc/fpv/ground.conf          # ground, fpv_ssh_telem_swarm
sudo nano /etc/fpv/air.conf          # seed, ports (or /etc/fpv/ground.conf)
sudo systemctl daemon-reload
sudo systemctl enable --now fpv@air  # or fpv@ground
```
Details in [Run as a service](#run-as-a-service). On the Radxa, also `config/systemd/fpv-camera.service` (and `rkaiq_3A.service` for a MIPI camera).

**6. Update**
```
git pull
git submodule update devourer        # only if the devourer pointer moved
cmake --build build -j
sudo install -m 755 build/fpv build/fpv_ssh build/fpv_ssh_telem build/fpv_ssh_multi build/fpv_ssh_telem_multi build/fpv_ssh_telem_swarm /usr/local/bin/
sudo systemctl restart fpv@air       # or fpv@ground, if installed as a service
```
Update both sides: the two ends must run the same version. To follow devourer upstream: `git submodule update --remote devourer`, then rebuild from step 2.

## How the hopping works
- **Hop order:** this is `devourer::HopSchedule`. With `--seed`, each round is a keyed SipHash permutation of `--channels`. Without a seed, it hops through the channels in order.
- **Sync:** every frame carries a 29-byte `HopSyncMarker` with the slot number and the phase in µs. The ground fits the air's "slot 0" time from these markers and corrects it gradually (gain 1/4, at most ±2 ms per marker). When the air side has no video, it sends a marker-only frame 4 times per slot.
- **Guard time:** the air side holds payload for `--guard-us` on each side of a slot edge (2.5 ms by default), so frames are not lost while the ground is still retuning.
- **Lost sync:** after 3 slots with no marker, the ground scans the channels again. It waits 2 rounds' worth of slots on each channel, which always catches the air side.
- **Retune:** both sides use `FastRetune` (cached RF writes). The air side prints `switch_us` with `-v`.

## Run
```
# air (drone)
./fpv air --seed 0123456789abcdef --channels 36,40,44,149 --slot-ms 20 --rate MCS3 -v
#   feed it RTP on udp://127.0.0.1:5600, e.g. the camera pipeline below

# ground
./fpv ground --seed 0123456789abcdef --channels 36,40,44,149 --slot-ms 20 \
             --udp-out 127.0.0.1:5600 -v
gst-launch-1.0 udpsrc port=5600 caps="application/x-rtp,media=video,encoding-name=H265" \
  ! rtph265depay ! avdec_h265 ! autovideosink sync=false
```
Both sides must use the same `--seed`, `--channels` and `--slot-ms`.

**STBC is on by default** in all programs (`fpv`, `fpv_ssh`, `fpv_ssh_telem`, `fpv_ssh_multi`). With a 2T2R adapter such as the RTL8812AU with two antennas, both TX chains send the single stream (Alamouti STBC), which gives transmit diversity against fades. It applies to one-stream rates only (`MCS0`..`MCS7`, VHT NSS 1); legacy rates such as `6M` are sent without it, and a 1T1R adapter drops the flag by itself. `--no-stbc` turns it off on that side (e.g. to compare in a trace run). The receiver needs no option.

**Short guard interval (SGI) is on by default** too, on HT/VHT rates (`MCS0`..): 400 ns instead of 800 ns, about 11% shorter frames for the same payload. `--no-sgi` turns it off, which can help on long paths with strong reflections. The receiver needs no option.

## Test without a camera (GStreamer test pattern)
On the air machine, run `fpv air` in one terminal and the test pattern (H.265 RTP) in a second one:
```
./build/fpv air --seed 0123456789abcdef --channels 36,40,44,149 --slot-ms 20 --rate MCS3 -v
gst-launch-1.0 -v videotestsrc is-live=true pattern=ball \
  ! video/x-raw,width=1280,height=720,framerate=30/1 \
  ! x265enc tune=zerolatency speed-preset=ultrafast bitrate=4000 key-int-max=30 \
      option-string="repeat-headers=1:intra-refresh=1" \
  ! rtph265pay config-interval=1 mtu=1400 \
  ! udpsink host=127.0.0.1 port=5600 sync=false
```
On the ground machine, run `fpv ground` in one terminal and the player in a second one:
```
./build/fpv ground --seed 0123456789abcdef --channels 36,40,44,149 --slot-ms 20 \
                   --udp-out 127.0.0.1:5600 -v
gst-launch-1.0 udpsrc port=5600 \
  caps="application/x-rtp,media=video,clock-rate=90000,encoding-name=H265" \
  ! rtpjitterbuffer latency=50 ! rtph265depay ! h265parse ! avdec_h265 ! videoconvert \
  ! autovideosink sync=false
```
For H.264 instead, use `x264enc tune=zerolatency speed-preset=ultrafast bitrate=4000 key-int-max=30 ! rtph264pay config-interval=-1 mtu=1400` on the air side, and `encoding-name=H264 ... ! rtph264depay ! avdec_h264` on the ground side.
`x265enc` comes from gst-plugins-bad and `x264enc` from gst-plugins-ugly; `avdec_*` comes from gst-libav. Keep `mtu` at 1400 so each RTP packet fits in one frame (fpv drops payloads over 3800 bytes).

## Camera (air side, GStreamer)
A USB/V4L2 camera (YUY2 640x480@30), H.265 with every frame a keyframe (`key-int-max=1`): a lost packet only damages the frame it belongs to, the next frame is clean.
```
gst-launch-1.0 v4l2src device=/dev/video0 \
  ! video/x-raw,format=YUY2,width=640,height=480,framerate=30/1 \
  ! videoconvert ! x265enc tune=zerolatency speed-preset=ultrafast bitrate=1000 key-int-max=1 \
  ! rtph265pay config-interval=1 mtu=1400 ! udpsink host=127.0.0.1 port=5600 sync=false
```
List the camera's modes with `v4l2-ctl -d /dev/video0 --list-formats-ext`. If a camera outputs MJPEG, replace `video/x-raw,...` with `image/jpeg,width=...,height=...,framerate=30/1 ! jpegdec`. `config-interval=1` resends the stream headers (VPS/SPS/PPS) every second, so the ground player can start or restart at any time.

Ground side (player for the camera stream, run next to `fpv ground`):
```
gst-launch-1.0 udpsrc port=5600 caps="application/x-rtp,media=video,clock-rate=90000,encoding-name=H265" \
  ! rtph265depay ! h265parse ! avdec_h265 ! videoconvert ! autovideosink sync=false
```

### Radxa ZERO 3W air (hardware H.265 encoder)
On the Radxa ZERO 3W the Rockchip MPP encoder (`mpph265enc`) replaces `x265enc`:
```
gst-launch-1.0 v4l2src device=/dev/video0 io-mode=dmabuf \
  ! video/x-raw,format=I420,width=640,height=480,framerate=30/1 \
  ! mpph265enc ! rtph265pay name=pay0 pt=96 config-interval=-1 mtu=1400 ! udpsink port=5600 host=127.0.0.1
```
The ground side uses the same player as above. To start everything at boot on the Radxa, install `fpv@air` as in [Run as a service](#run-as-a-service), then copy `config/systemd/fpv-camera.service` (and `rkaiq_3A.service` for a MIPI camera) to `/etc/systemd/system/` and `sudo systemctl daemon-reload && sudo systemctl enable --now fpv-camera`.

## SSH to the drone over the link (`fpv_ssh`)
`fpv_ssh` is `fpv` plus a bi-directional IP link: both sides create a TUN interface and carry its packets over the hopping radio, so ordinary `ssh` (and anything else over IP) works between them. Video is unchanged.

- **Air → ground:** IP packets ride in the air's slots, ahead of video.
- **Ground → air:** the ground transmits only while locked, inside the current slot and clear of both edges (`--guard-us`). Both adapters now transmit and receive (half duplex; the chip's carrier sense avoids talking over each other). TCP retransmits what the radio drops.
- Needs root (or `CAP_NET_ADMIN`) for the TUN.

```
# air (drone)
sudo ./build/fpv_ssh air    --seed 0123456789abcdef -v        # fpv0 = 10.5.0.2
# ground
sudo ./build/fpv_ssh ground --seed 0123456789abcdef -v        # fpv0 = 10.5.0.1
ssh radxa@10.5.0.2
```
Options on top of fpv's: `--tun NAME` (default `fpv0`, `off` = video only), `--tun-addr CIDR` (default air `10.5.0.2/24`, ground `10.5.0.1/24`), `--tun-mtu N` (default 1400). `--rate` and `--guard-us` apply to both sides. With `-v`, each side also prints `ip up/down` packet counters. Use `fpv_ssh` on **both** sides (it does not interoperate with plain `fpv` for the IP part).

## Telemetry over the link (`fpv_ssh_telem`)
`fpv_ssh_telem` is `fpv_ssh` plus a two-way telemetry link (e.g. MAVLink to a flight controller). On the air side it reads and writes a serial port. On the ground it sends downlink telemetry to UDP 4242 and takes uplink telemetry from UDP 4243.

```
drone  /dev/ttyS4 115200  <==radio==>  ground  udp 127.0.0.1:4242 (down)
                                               udp :4243         (up)
```

```sh
# air (drone)
sudo ./build/fpv_ssh_telem air    --seed 0123456789abcdef -v
# ground
sudo ./build/fpv_ssh_telem ground --seed 0123456789abcdef -v
```

Ports and devices, all optional:

| side | option | default | what |
|---|---|---|---|
| air | `--udp-port N` | `5600` | video in (from the camera pipeline) |
| air | `--serial DEV` | `/dev/ttyS4` | telemetry serial port (`off` = none) |
| air | `--baud N` | `115200` | serial speed (raw 8N1, no flow control) |
| ground | `--udp-out H:P` | `127.0.0.1:5600` | video out (to the player) |
| ground | `--telem-out H:P` | `127.0.0.1:4242` | telemetry down (to the GCS) |
| ground | `--telem-in PORT` | `4243` | telemetry up (from the GCS; `0` = off) |
| both | `--tun NAME` / `--tun-addr CIDR` | `fpv0`, air `10.5.0.2/24`, ground `10.5.0.1/24` | IP link for ssh (`off` = none) |

Example, video to port 5700 on the ground:

```sh
sudo ./build/fpv_ssh_telem ground --seed 0123456789abcdef --udp-out 127.0.0.1:5700 -v
gst-launch-1.0 udpsrc port=5700 ! ...   # player listens on the same port
``` With MAVLink, point the GCS to listen on UDP 4242 and send to the ground's port 4243 (for example, in QGroundControl a UDP link on port 4242 with target host `127.0.0.1:4243`).

Serial bytes are batched (255 B or 10 ms) and sent ahead of IP and video. Each UDP datagram to 4243 goes up as one frame, ahead of ssh traffic. Nothing is retransmitted. Use `fpv_ssh_telem` on both sides. Not yet tested on hardware.

## Two bands at once (`fpv_ssh_telem_multi`)
`fpv_ssh_telem_multi` does everything `fpv_ssh_telem` does (video, ssh, telemetry), but with **two adapters on each side**: one hops on 2.4 GHz, the other on 5 GHz. Every packet, in both directions, gets a sequence number and goes out on both bands. The receiver keeps the first copy that arrives and drops the second. There is no FEC: the second band is the redundancy.

| link | adapter | hopset (default) | seed |
|---|---|---|---|
| 0 | `--usb0` (default: first adapter found) | `--channels0 1,6,11` (2.4 GHz) | `--seed0` (or `--seed`) |
| 1 | `--usb1` (default: second adapter found) | `--channels1 149,153,157,161` (5 GHz) | `--seed1` (or `--seed`) |

Each link is its own hopping radio with its own sync markers; each ground adapter follows its own air adapter. On the drone, both adapters run from one clock and **go quiet together** at the end of every slot (`--quiet-us`, default 3000). The ground sends its uplink (ssh, telemetry) only in that window, so the drone's receivers are never deafened by its own transmitter on the other band:

```
| guard 2.5 ms | air: telemetry, IP, video (both bands) | quiet 3 ms: ground uplink | guard 2.5 ms |
```

```sh
# drone (2 adapters)
sudo ./build/fpv_ssh_telem_multi air    --seed 0123456789abcdef -v
# ground (2 adapters)
sudo ./build/fpv_ssh_telem_multi ground --seed 0123456789abcdef -v
ssh radxa@10.5.0.2
```

Ports and addresses are the same as `fpv_ssh_telem`: video `--udp-port 5600` on the air, `--udp-out 127.0.0.1:5600` on the ground; telemetry `--serial /dev/ttyS4 --baud 115200` on the air, `--telem-out 127.0.0.1:4242` / `--telem-in 4243` on the ground; TUN `fpv0` 10.5.0.2 (air) / 10.5.0.1 (ground). Both sides print which adapters they found; pin them with `--usb0 BUS:PORT --usb1 BUS:PORT` (from `lsusb -t`) so the 2.4 GHz link always uses the same adapter. `--channels0/1`, `--seed0/1`, `--slot-ms`, `--guard-us` and `--quiet-us` must match on both sides.

With `-v`, the `dedup` lines show, per stream (`H` video, `T` IP, `M` telemetry), how many packets each link delivered first, and how many arrived on link 0 only, link 1 only or both. `--trace runN` writes `runN_link0.csv` and `runN_link1.csv` (one row per slot, as for `fpv`) and `runN_pkts.csv` (one row per received packet: `t_us,stream,seq,mask`, where mask 1 = 2.4 GHz only, 2 = 5 GHz only, 3 = both).

Not compatible on air with the other programs (different frame header). Put the two adapters on each side a few tens of cm apart. To start it at boot, see [Run as a service](#run-as-a-service) (`config/fpv/*-telem-multi.conf`). Not yet tested on hardware.

## Several drones, one ground (`fpv_ssh_telem_swarm`)
`fpv_ssh_telem_swarm` flies several drones (default 3, up to 8) from **one ground station with two adapters** (one on 2.4 GHz, one on 5 GHz). Each drone also has two adapters. Every drone gets video, ssh and telemetry, and every packet goes out on both bands (first copy wins, no FEC), as in `fpv_ssh_telem_multi`.

The **ground is the hop master**: its two adapters hop on one clock and send sync beacons at the start of every slot. All drones lock onto those beacons and hop with it, then take turns inside each slot:

```
| guard 2.5 | ground 2 (beacons, ssh/telemetry up) | 1 | drone 0 3.3 | 1 | drone 1 3.3 | 1 | drone 2 3.3 | guard 2.5 |   (ms, 20 ms slot)
```

Each drone gets about 3.3 ms of every 20 ms slot on both bands, roughly 4 Mbit/s of MCS3 airtime: keep the video at 1 to 2 Mbit/s.

```sh
# drone 0, 1, 2 (2 adapters each)
sudo ./build/fpv_ssh_telem_swarm air --drones 3 --drone 0 --seed 0123456789abcdef -v
sudo ./build/fpv_ssh_telem_swarm air --drones 3 --drone 1 --seed 0123456789abcdef -v
sudo ./build/fpv_ssh_telem_swarm air --drones 3 --drone 2 --seed 0123456789abcdef -v
# ground (2 adapters)
sudo ./build/fpv_ssh_telem_swarm ground --drones 3 --seed 0123456789abcdef -v
```

| drone | `--drone` | ssh | video on ground | telemetry down / up on ground |
|---|---|---|---|---|
| 0 | `0` | `ssh radxa@10.5.0.2` | udp 5600 | 4242 / 4243 |
| 1 | `1` | `ssh radxa@10.5.0.3` | udp 5601 | 4252 / 4253 |
| 2 | `2` | `ssh radxa@10.5.0.4` | udp 5602 | 4262 / 4263 |

On each drone the camera still sends to local udp 5600 and the flight controller is on `/dev/ttyS4` 115200 (`--udp-port`, `--serial`, `--baud`). The ground has one TUN, `fpv0` 10.5.0.1/24, and routes ssh to the right drone by its address. Ground options: `--udp-out H:P` (drone k on P+k), `--telem-out H:P` (P+10k), `--telem-in P` (P+10k). With **`--telem-shared`** on the ground, all drones use one port pair instead: every drone's telemetry goes to 4242, and everything received on 4243 is sent to all drones. This is the Paparazzi `link -udp` setup (downlink 4242, uplink 4243): each aircraft must have its own `AC_ID` in `conf.xml`, and each autopilot only acts on uplink messages carrying its own `ac_id`. The drones cut the serial stream into whole PPRZLINK frames (STX `0x99`, length byte), so each datagram holds complete frames and frames from different drones never mix on the shared port; `--telem-raw` on a drone turns that off for non-PPRZ telemetry. Drone option: `--lead-us`. Every host must agree on `--drones`, `--seed` (or `--seed0/--seed1`), `--channels0/--channels1` (default 1,6,11 and 149,153,157,161), `--slot-ms`, `--guard-us`, `--ground-us` and `--gap-us`. Adapters: without `--usb0/--usb1` the lower bus/port one is link 0 (2.4 GHz).

With `-v` the ground prints one line per drone (heard now / LOST, video, ip, telemetry, and which band delivered first). A drone prints `LOCK`/`scan` and its counters; a drone transmits only while locked to the ground. `--trace runN` writes `runN_link0.csv`, `runN_link1.csv` (per slot) and `runN_pkts.csv` (`t_us,drone,stream,seq,mask`, mask 1 = 2.4 GHz only, 2 = 5 GHz only, 3 = both).

As a service: `config/fpv/air-swarm.conf` (set `--drone` on each drone) and `config/fpv/ground-swarm.conf`, see [Run as a service](#run-as-a-service). Not compatible on air with the other programs. Not yet tested on hardware.

## Two drones, one ground with two adapters (`fpv_ssh_multi`)
`fpv_ssh_multi` runs two independent `fpv_ssh` links. The ground host has two adapters, one per drone, and runs both links in one process. Each drone has one adapter. The links use disjoint hopsets (one UNII band each) and their own MAC addresses, so they never share a channel.

| link | drone | ground TUN | drone TUN | hopset (default) | video on ground |
|---|---|---|---|---|---|
| 0 | `air --link 0` | `fpv0` 10.5.0.1 | 10.5.0.2 | 36,40,44,48 | udp 5600 |
| 1 | `air --link 1` | `fpv1` 10.5.1.1 | 10.5.1.2 | 149,153,157,161 | udp 5601 |

```sh
# drone 0
sudo ./build/fpv_ssh_multi air --link 0 --seed 0123456789abcdef -v
# drone 1
sudo ./build/fpv_ssh_multi air --link 1 --seed 0123456789abcdef -v
# ground (both adapters plugged in)
sudo ./build/fpv_ssh_multi ground --seed 0123456789abcdef -v

ssh radxa@10.5.0.2     # drone 0
ssh radxa@10.5.1.2     # drone 1
```

Video players on the ground: the camera pipeline above with `port=5600` for drone 0 and `port=5601` for drone 1. Each drone's camera still sends to its local `udp 5600`.

The ground picks the first two known adapters in bus/port order (it prints what it found). To pin them, use `lsusb -t` and pass `--usb0 BUS:PORT --usb1 BUS:PORT` (e.g. `--usb0 1:1 --usb1 1:2`). Other ground options: `--channels0/--channels1 LIST` (must match each drone's `--channels`), `--udp-out H:P` (link k goes to P+k), `--tun BASE` (default `fpv`, giving `fpv0`/`fpv1`), `--tun-addr0/--tun-addr1`. `--trace runN` on the ground writes `runN_ground0.csv` and `runN_ground1.csv`.

Keep the two ground adapters a few tens of cm apart (USB extension cables): one adapter's uplink burst can desense the other's receiver even channels apart. Not yet tested on hardware.

## Run as a service
One systemd template, `config/systemd/fpv@.service`, runs either side at boot: `fpv@air` on the drone, `fpv@ground` on the ground. The program and its options come from `/etc/fpv/air.conf` or `/etc/fpv/ground.conf`, so the same unit runs `fpv`, `fpv_ssh`, `fpv_ssh_telem` (the default), `fpv_ssh_multi` or `fpv_ssh_telem_multi`. It runs as root (USB, TUN, serial port) and restarts on failure.

```sh
cd ia-rep
sudo install -m 755 build/fpv build/fpv_ssh build/fpv_ssh_telem build/fpv_ssh_multi build/fpv_ssh_telem_multi build/fpv_ssh_telem_swarm /usr/local/bin/
sudo install -d /etc/fpv
sudo install -m 644 config/systemd/fpv@.service /etc/systemd/system/

# drone
sudo install -m 644 config/fpv/air.conf /etc/fpv/
sudo nano /etc/fpv/air.conf               # seed, ports, serial
sudo systemctl daemon-reload
sudo systemctl enable --now fpv@air

# ground
sudo install -m 644 config/fpv/ground.conf /etc/fpv/
sudo nano /etc/fpv/ground.conf            # seed, --udp-out, telemetry ports
sudo systemctl daemon-reload
sudo systemctl enable --now fpv@ground
```

`/etc/fpv/air.conf`:

```sh
FPV_BIN=/usr/local/bin/fpv_ssh_telem
FPV_ARGS="--seed 0123456789abcdef --udp-port 5600 --serial /dev/ttyS4 --baud 115200"
```

`/etc/fpv/ground.conf`:

```sh
FPV_BIN=/usr/local/bin/fpv_ssh_telem
FPV_ARGS="--seed 0123456789abcdef --udp-out 127.0.0.1:5600 --telem-out 127.0.0.1:4242 --telem-in 4243"
```

**`fpv_ssh_telem_multi` as a service** (2 adapters per side): same unit, use the ready-made configs instead:

```sh
# drone
sudo install -m 644 config/fpv/air-telem-multi.conf /etc/fpv/air.conf
sudo systemctl daemon-reload && sudo systemctl enable --now fpv@air
# ground
sudo install -m 644 config/fpv/ground-telem-multi.conf /etc/fpv/ground.conf
sudo systemctl daemon-reload && sudo systemctl enable --now fpv@ground
```

They set `FPV_BIN=/usr/local/bin/fpv_ssh_telem_multi` and the two hopsets (`--channels0 1,6,11 --channels1 149,153,157,161`). Without `--usb0/--usb1`, the program sorts the adapters by USB bus then port: the lower one is link 0 (2.4 GHz). That is stable across reboots as long as the adapters stay in the same sockets. To choose explicitly, each config has a commented `FPV_ARGS` line with `--usb0 BUS:PORT --usb1 BUS:PORT` (values from `lsusb -t` or the `found ... bus B port P` log line). To switch back to single-adapter `fpv_ssh_telem`, copy `config/fpv/air.conf` / `ground.conf` again and restart.

Day to day:

```sh
sudo systemctl restart fpv@air          # after editing the .conf or rebuilding
systemctl status fpv@air
journalctl -u fpv@air -f                # logs (add -v to FPV_ARGS for per-second stats)
sudo systemctl disable --now fpv@air    # stop running at boot
```

After `git pull` and a rebuild, run the `install -m 755 build/...` line again, then restart the service. Stop the service before running `fpv` by hand: only one program can hold the adapter.

## Trace for analysis (`--trace`)
Add `--trace FILE.csv` on either side to get one CSV row per slot, then analyse with `tools/trace_analyze.py traces/runN` (one run in detail) or `tools/trace_analyze.py traces/run*_air.csv` (one line per run):
```
./build/fpv air    ... --trace air.csv
./build/fpv ground ... --trace ground.csv
```
- **air.csv:** `t_us,slot,channel,switch_us,sent,bytes,fail,drop,toobig,queue`
- **ground.csv:** `t_us,slot,channel,state,retune_us,frames,payload,bytes,crc_drop,markers,rssi,snr`

`slot` is the air's slot number on both sides (ground writes `-1` while scanning), so join the two files on `slot` to get delivery per slot and per channel. `t_us` is local time since start on each host. `rssi`/`snr` are path-A averages over the dwell's good frames. The file is written when fpv exits cleanly (Ctrl-C).

## Tuning sync (`--lead-us`, ground)
The ground fits the air's slot clock from markers stamped when each frame is built, but the frame goes on air later (USB + chip TX queue), so the ground's slot edge lags the air's. `--lead-us N` makes the ground retune N µs early (default 1000, which gave the best bench result). Compare delivery in the trace; more than the real latency makes the ground leave the old channel too soon and lose the end of each slot instead.

## Limits
- There is no FEC and no encryption. Each lost frame is one lost RTP packet. Put wfb-ng's FEC, or your own, in front of `fpv air` if you need it.
- The seed hides the hop order, but the marker frames are not authenticated. devourer's `hopset/` code (the adaptive mode in the demos) adds authenticated control and dropping bad channels.
- The link is 20 MHz only. Payloads larger than 3800 bytes are dropped and counted in `toobig`.
