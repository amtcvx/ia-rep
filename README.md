# fpv-fhss: an FHSS video link on libdevourer

`fpv.cpp` is one program built on libdevourer for an RTL8812AU (Jaguar1) adapter. It finds an ASUS USB-AC56 (0b05:17d2) or a plain Realtek RTL8812AU (0bda:8812) on its own; `--vid/--pid` pick another one.

- **`fpv air`** (drone) reads UDP datagrams, such as H.265 RTP from a GStreamer camera pipeline, on `--udp-port`. It sends each datagram as one 802.11 frame and changes channel every `--slot-ms`.
- **`fpv ground`** finds the air side's hop clock, then changes channel in step with it. It forwards each payload as UDP to `--udp-out`.

## Install
You need git, cmake, a C++20 compiler, pkg-config and libusb-1.0-dev.

**1. Clone with the devourer submodule**
```
git clone --recursive git@github.com:amtcvx/ia-rep.git
cd ia-rep
```
Over SSH, devourer itself clones fine. devourer's own `reference/` submodules (vendor driver copies, not used by the build) use HTTPS and may fail when port 443 is blocked; that is harmless. To skip them, clone without `--recursive` and run `git submodule update --init devourer`.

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

**3. Build fpv against it**
```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DDEVOURER_LIB=$PWD/devourer/build/libdevourer.a
cmake --build build -j
```
This makes one binary, `build/fpv`. Leaving out `-DDEVOURER_LIB` also works: CMake then builds a Jaguar1-only library from the submodule itself.

**4. USB access without sudo** (ASUS USB-AC56 and RTL8812AU)
```
sudo tee /etc/udev/rules.d/99-openipc-devourer.rules <<'EOF'
SUBSYSTEM=="usb", ATTR{idVendor}=="0b05", ATTR{idProduct}=="17d2", MODE="0666"
SUBSYSTEM=="usb", ATTR{idVendor}=="0bda", ATTR{idProduct}=="8812", MODE="0666"
EOF
sudo udevadm control --reload-rules && sudo udevadm trigger   # then replug
```
If a kernel driver holds the adapter (`lsusb -t` shows `Driver=...`), blacklist it, for example `rtw88_8812au`.

Update devourer later with `git submodule update --remote devourer`.

## Radxa ZERO 3W (air side)
The ZERO 3W (RK3566, 4x Cortex-A55, arm64) runs `fpv air` and the camera pipeline. Written for Radxa OS (Debian 12, arm64); not yet tested on the board.

**Hardware**
- Plug the RTL8812AU into the **USB 3.0 host** Type-C port (via a Type-C to A adapter). The other Type-C port is USB 2.0 OTG and powers the board.
- The adapter draws a lot of current when transmitting: use a solid 5 V / 3 A supply, or a powered hub, otherwise the adapter resets mid-flight.

**1. Packages**
```
sudo apt update
sudo apt install -y git cmake build-essential pkg-config libusb-1.0-0-dev \
  gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
  gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly gstreamer1.0-libav v4l-utils
```

**2. Clone**

The board usually has HTTPS but no GitHub SSH key, while the devourer submodule URL is SSH. Clone over HTTPS, point the submodule at HTTPS for this clone only, and skip `--recursive` (devourer's `reference/` submodules are not needed):
```
mkdir -p ~/tmp && cd ~/tmp
git clone https://github.com/amtcvx/ia-rep.git && cd ia-rep
git config submodule.devourer.url https://github.com/OpenIPC/devourer.git
git submodule update --init devourer
```
Already ran `git clone --recursive` and got `Permission denied (publickey)`? Just run the `git config` and `git submodule update` lines above inside the clone.
Or, once per board, make every GitHub SSH URL use HTTPS: `git config --global url."https://github.com/".insteadOf "git@github.com:"`.

On 1–2 GB boards add swap before building, or the compiler may get killed:
`sudo fallocate -l 2G /swapfile && sudo chmod 600 /swapfile && sudo mkswap /swapfile && sudo swapon /swapfile`

**3. CMake part 1: libdevourer.a, Jaguar1 (RTL8812AU) only**
```
cd ~/tmp/ia-rep/devourer
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DDEVOURER_8814=OFF \
  -DDEVOURER_JAGUAR2_8822B=OFF -DDEVOURER_JAGUAR2_8821C=OFF \
  -DDEVOURER_JAGUAR3_8822C=OFF -DDEVOURER_JAGUAR3_8822E=OFF \
  -DDEVOURER_8733B=OFF -DDEVOURER_KESTREL_8852B=OFF -DDEVOURER_KESTREL_8852C=OFF
cmake --build build --target devourer -j2
```
Result: `devourer/build/libdevourer.a`.

**4. CMake part 2: fpv against that library**
```
cd ~/tmp/ia-rep
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DDEVOURER_LIB=$PWD/devourer/build/libdevourer.a
cmake --build build -j2
```
Result: `build/fpv`.

**5. USB access and kernel driver** — install the udev rule from Install step 4, then make sure no kernel driver claims the adapter (Radxa kernels may ship one):
```
lsusb -t                       # Driver=... on the RTL8812AU line means a kernel driver holds it
lsmod | grep -i -E '8812|88xx|rtw88'
echo -e "blacklist 88XXau\nblacklist 8812au\nblacklist rtw88_8812au" | sudo tee /etc/modprobe.d/no-8812au.conf
sudo reboot
```

**6. Stable timing** — the hop clock is software-timed, so keep the CPU from down-clocking:
```
echo performance | sudo tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor
```
(Add it to `/etc/rc.local` or a systemd unit to survive reboots.)

**7. Run**
```
./build/fpv air --seed 0123456789abcdef --channels 36,40,44,149 -v
```
plus the camera pipeline from the Camera section. Software `x265enc ultrafast` at 640x480@30 fits on the A55 cores. If your image has the Rockchip MPP GStreamer plugin (`gst-inspect-1.0 mpph265enc` finds it), the hardware encoder frees the CPU:
```
gst-launch-1.0 v4l2src device=/dev/video0 ! video/x-raw,format=YUY2,width=640,height=480,framerate=30/1 \
  ! videoconvert ! video/x-raw,format=NV12 ! mpph265enc bps=1000000 gop=1 \
  ! h265parse config-interval=1 ! rtph265pay config-interval=1 mtu=1400 \
  ! udpsink host=127.0.0.1 port=5600 sync=false
```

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

## Trace for analysis (`--trace`)
Add `--trace FILE.csv` on either side to get one CSV row per slot:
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
