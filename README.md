# fpv-fhss: an FHSS video link on libdevourer

`fpv.cpp` is one program built on libdevourer for an RTL8812AU (Jaguar1) adapter. The defaults are set for the ASUS USB-AC56 (0b05:17d2).

- **`fpv air`** (drone) reads UDP datagrams, such as RTP from majestic, on `--udp-port`. It sends each datagram as one 802.11 frame and changes channel every `--slot-ms`.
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

**4. USB access without sudo** (ASUS USB-AC56)
```
echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="0b05", ATTR{idProduct}=="17d2", MODE="0666"' \
  | sudo tee /etc/udev/rules.d/99-openipc-devourer.rules
sudo udevadm control --reload-rules && sudo udevadm trigger   # then replug
```
If a kernel driver holds the adapter (`lsusb -t` shows `Driver=...`), blacklist it, for example `rtw88_8812au`.

Update devourer later with `git submodule update --remote devourer`.

## How the hopping works
- **Hop order:** this is `devourer::HopSchedule`. With `--seed`, each round is a keyed SipHash permutation of `--channels`. Without a seed, it hops through the channels in order.
- **Sync:** every frame carries a 29-byte `HopSyncMarker` with the slot number and the phase in µs. The ground fits the air's "slot 0" time from these markers and corrects it gradually (gain 1/4, at most ±2 ms per marker). When the air side has no video, it sends a marker-only frame 4 times per slot.
- **Guard time:** the air side holds payload for `--guard-us` on each side of a slot edge (1.5 ms by default), so frames are not lost while the ground is still retuning.
- **Lost sync:** after 3 slots with no marker, the ground scans the channels again. It waits 2 rounds' worth of slots on each channel, which always catches the air side.
- **Retune:** both sides use `FastRetune` (cached RF writes). The air side prints `switch_us` with `-v`.

## Run
```
# air (drone)
./fpv air --seed 0123456789abcdef --channels 149,153,157,161,165 --slot-ms 20 --rate MCS3 -v
#   point majestic's stream output at udp://127.0.0.1:5600

# ground
./fpv ground --seed 0123456789abcdef --channels 149,153,157,161,165 --slot-ms 20 \
             --udp-out 127.0.0.1:5600 -v
gst-launch-1.0 udpsrc port=5600 caps="application/x-rtp,media=video,encoding-name=H265" \
  ! rtph265depay ! avdec_h265 ! autovideosink sync=false
```
Both sides must use the same `--seed`, `--channels` and `--slot-ms`.

## Limits
- There is no FEC and no encryption. Each lost frame is one lost RTP packet. Put wfb-ng's FEC, or your own, in front of `fpv air` if you need it.
- The seed hides the hop order, but the marker frames are not authenticated. devourer's `hopset/` code (the adaptive mode in the demos) adds authenticated control and dropping bad channels.
- The link is 20 MHz only. Payloads larger than 3800 bytes are dropped and counted in `toobig`.
