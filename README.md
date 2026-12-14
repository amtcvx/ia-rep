# fpv-fhss: an FHSS video link on libdevourer

`fpv.cpp` is one program built on libdevourer for an RTL8812AU (Jaguar1) adapter. The defaults are set for the ASUS USB-AC56 (0b05:17d2).

- **`fpv air`** (drone) reads UDP datagrams, such as RTP from majestic, on `--udp-port`. It sends each datagram as one 802.11 frame and changes channel every `--slot-ms`.
- **`fpv ground`** finds the air side's hop clock, then changes channel in step with it. It forwards each payload as UDP to `--udp-out`.

## How the hopping works
- **Hop order:** this is `devourer::HopSchedule`. With `--seed`, each round is a keyed SipHash permutation of `--channels`. Without a seed, it hops through the channels in order.
- **Sync:** every frame carries a 29-byte `HopSyncMarker` with the slot number and the phase in µs. The ground fits the air's "slot 0" time from these markers and corrects it gradually (gain 1/4, at most ±2 ms per marker). When the air side has no video, it sends a marker-only frame 4 times per slot.
- **Guard time:** the air side holds payload for `--guard-us` on each side of a slot edge (1.5 ms by default), so frames are not lost while the ground is still retuning.
- **Lost sync:** after 3 slots with no marker, the ground scans the channels again. It waits 2 rounds' worth of slots on each channel, which always catches the air side.
- **Retune:** both sides use `FastRetune` (cached RF writes). The air side prints `switch_us` with `-v`.

## Build
The build makes one binary, `build/fpv`.
```
git clone git@github.com:amtcvx/ia-rep.git
cd ia-rep && git submodule update --init devourer   # NOT --recursive: devourer's reference/ submodules are not needed
cmake -S . -B build \
      -DDEVOURER_LIB=/path/to/libdevourer.a     # omit to build the lib from the submodule (Jaguar1 only)
cmake --build build -j
```
Update devourer with `git submodule update --remote devourer`.
You need libusb-1.0-dev, pkg-config and a C++20 compiler.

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
