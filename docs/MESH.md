# fpv mesh: drones connected to each other and to the ground

Design for a new program (working name `fpv_mesh`), built from the pieces of
`fpv_ssh_telem_swarm`. Status: **design only, no code yet** (2026-12-28).

## 1. Requirements

| # | Requirement |
|---|---|
| R1 | Up to **6 drones** plus one ground station (7 nodes). |
| R2 | Drones may fly **beyond the ground's range**: traffic must be relayed drone to drone (multi-hop). |
| R3 | Drones exchange **positions and video**, with each other and with the ground. |
| R4 | The mesh **keeps working without the ground** (ground off, out of range, crashed). |
| R5 | **Maximum redundancy**: everything is sent on **both 2.4 GHz and 5 GHz**. |
| R6 | Same stack as today: RTL8812AU on libdevourer, FHSS, GStreamer H.265 video, PPRZLINK telemetry, ssh, **no FEC**. |

## 2. What we reuse

| From | Piece |
|---|---|
| fpv / fpv_ssh | FHSS hop schedule (`HopSchedule`), `HopSyncMarker`, slot clock fit (slew 1/4, ±2 ms clamp, snap after 3), guard bands, `--trace` |
| fpv_ssh_telem | serial telemetry, TUN for IP |
| fpv_ssh_telem_multi | two adapters per node, every packet on both bands, sequence numbers, lock-free first-copy-wins dedup (1024 window), per-packet trace of which band delivered |
| fpv_ssh_telem_swarm | one master clock for both bands, beacons, TDMA turns per node, PPRZ frame cutting, `--telem-shared`, keepalive, clock offset fix |

## 3. Nodes and radios

- Node ids: **0 = ground**, **1..6 = drones**. One id per host, given on the command line (`--node K`).
- Every node, ground included, has **two adapters**: link 0 on 2.4 GHz (default hopset 1,6,11), link 1 on 5 GHz (default 149,153,157,161). Each band has its own seed and hopset.
- Both adapters of a node run on **one slot clock**, so both bands share one turn plan.
- Every frame (sync, positions, telemetry, IP, video) is sent on **both bands** with the same sequence number; receivers keep the first copy (R5).

## 4. Time grid (TDMA, both bands)

Every slot (default 20 ms) is cut into turns, one per node, in id order:

```
| guard | node 0 | gap | node 1 | gap | ... | node 6 | gap | extra pool | guard |
```

- **Guard** (2.5 ms each edge): nobody transmits while radios retune.
- **Base turn** per node: fixed, the same size for everyone, always valid (needs no coordination).
- **Gap** (1 ms) between turns: absorbs clock error, which grows with each relay hop (section 5).
- **Extra pool**: the rest of the slot, handed out by the master to nodes that need it, mainly relays (section 9).
- A node listens on both bands in every turn that is not its own. Since every node hears every frame in range, **drone-to-drone links come for free**. There is one speaker at a time across the whole mesh: no collisions and no hidden-node problem, at the cost of no spatial reuse (fine at 7 nodes).

Airtime per band (MCS3 with SGI, about 26 Mbit/s effective):

| slot | turns + gaps | usable for data | total mesh capacity | per node (equal split) | latency per hop |
|---|---|---|---|---|---|
| 20 ms | 7 x 1 ms gaps | 8 ms (40%) | about 10 Mbit/s | about 1.5 Mbit/s | up to 20 ms |
| 40 ms | 7 x 1 ms gaps | 28 ms (70%) | about 18 Mbit/s | about 2.6 Mbit/s | up to 40 ms |

The two bands carry the same data, so redundancy does **not** add capacity: these numbers are the whole budget. Default: 20 ms (latency), with 40 ms as an option when more video is needed.

## 5. Sync without a fixed master

**Stratum.** Every beacon carries the sender's stratum: 0 for the master, 1 for a node that hears the master directly, 2 for a node that hears a stratum-1 node, and so on. A node fits its clock to the beacons of the **lowest stratum it hears** (both bands feed one fit, as in swarm), and sends its own beacon, with its stratum, at the start of its turn. A drone out of the master's range therefore locks through a neighbour (R2). Maximum stratum 3: each hop adds fit error, and the 1 ms gap covers about 3 hops.

**Master.** The ground is master when present (node 0 has top priority). Otherwise the **lowest-id node** that is reachable becomes master:

- A node that hears no beacon of stratum lower than its own for 10 slots starts a takeover timer of `id x 5` slots.
- If no beacon from a lower-id candidate arrives before the timer runs out, it declares itself master (stratum 0).
- The new master **keeps the current slot count and epoch** (it just stops following and starts leading), so no node has to re-sync and nothing stops flying (R4).
- When the ground comes back, its beacon (id 0) wins and the drones follow it again, with the same slot numbering, since the ground had been following too.

**Merging two clusters.** Beacons carry the master id. A node that hears a beacon from a cluster whose master has a lower id switches to it (one clock snap) and its own cluster follows within a few slots. Turns are tied to node ids, so after the merge nobody collides.

## 6. Frame format (v2)

```
radiotap | 802.11 header (SA = mesh SA, per band) |
'F' type len16 | sess16 seq32 | src dst via ttl | flags | payload | [HopSyncMarker]
```

| field | meaning |
|---|---|
| type | `B` beacon, `P` position, `M` telemetry (PPRZ), `T` IP, `H` video, `R` stream request |
| sess, seq | per source and stream; dedup key is (src, stream, sess, seq) |
| src | original sender (node id) |
| dst | final destination, or `0xff` for everyone |
| via | the one neighbour that should relay this copy, or `0xff` for flooding |
| ttl | hops left; decremented by each relay, dropped at 0 |
| flags | band of the original send, stratum of the sender |
| marker | on beacons, and on every frame from a node of stratum < 3 |

Dedup works across bands **and** across relays: a packet heard directly and again through a relay, on either band, is delivered once. That also stops relay loops.

## 7. Beacons and neighbour table

A beacon (sent first in every turn, on both bands) carries:

- master id, own stratum, epoch, slot count (the `HopSyncMarker`)
- turn plan version (section 9)
- **distance to the ground**: the sender's best path cost (ETX-style, below), or "none" without a ground
- a short neighbour summary: for each node heard in the last second, its id and the delivery ratio seen on 2.4 and on 5 GHz

From beacons, every node keeps a **neighbour table**: per neighbour and per band, the share of that neighbour's beacons received over the last 2 s (it sends one per slot per band, so the ratio is exact). A neighbour is **reachable** if either band works (R5). Link cost = 1 / best band ratio. 2.4 GHz will usually reach further and keep the mesh together when 5 GHz drops out.

## 8. Traffic classes

**Positions and telemetry (flooded).**
- Each drone's PPRZ telemetry (cut on PPRZ frames, as in swarm) goes out with `dst = 0xff`, `via = 0xff`, ttl 3.
- Every node that receives a packet for the first time re-sends it once, in its own turn, on both bands (dedup prevents storms).
- Every node, and the ground, therefore sees every drone's position and telemetry (R3), with or without the ground (R4). Paparazzi's inter-aircraft features (ACINFO, TCAS, formation) work from the drones' own downlink.
- Ground uplink (Paparazzi `link` on 4243) is flooded the same way; each autopilot keeps messages for its own `AC_ID`.
- Budget: 6 drones x about 2 KB/s x 3 relays is about 0.3 Mbit/s, which is small.

**Video (routed, not flooded).**
- Video goes toward a **sink**: the ground when present, otherwise a drone chosen with `--sink K` (or none: video stays local).
- Each node picks as next hop the reachable neighbour with the lowest distance to the sink, and sets `via` to it. Only that neighbour relays the packet (ttl 3), so a stream costs one transmission per hop, not one per node.
- **Streams on request.** A drone in direct range of the sink always sends its video. A drone that needs relaying only sends when the sink asks for it (`R` frames, flooded): the ground chooses, for example, 2 relayed streams at a time. This is what keeps the budget (section 4) from being swamped.
- Bitrate: 0.5 to 1 Mbit/s per drone (x265 all-intra or intra-refresh as today); MCS4 on short hops when link quality allows.
- Drone-to-drone video (R3): the same routing with `dst` = that drone, on request.

**IP / ssh.**
- Phase 1 to 5: IP only to direct neighbours (TUN per node, 10.5.0.(1+id)).
- Phase 6: our layer becomes a one-hop broadcast link exposed as a TAP (Ethernet) interface, and **batman-adv** runs on top to route ssh over several hops. Our layer then does not relay `T` frames itself.

## 9. Turn plan (load-based)

- Base turns are fixed and always valid, so a node that missed an update can still speak without colliding.
- Every node reports its queue depth (video waiting, relayed traffic) in its beacon.
- Once a second, the master computes how to split the **extra pool** (mostly to relays carrying requested streams) and announces the plan with a version and an "effective from slot S" set 25 slots ahead, repeated in every beacon.
- A node uses its extra share only if it has the current plan version. Otherwise it stays in its base turn. A missed update costs capacity, never a collision.

## 10. Ground station

- Same program, `--node 0`, two adapters.
- Outputs as in swarm: video of drone k on udp 5600+k, telemetry on 4242/4243 shared (Paparazzi `link -udp`), TUN `fpv0` 10.5.0.1.
- Adds a mesh status line with `-v`: per node, stratum, master, distance, best band, link ratios, and which streams are being relayed by whom.

## 11. Limits and risks

- **Capacity:** about 10 Mbit/s per band for the whole mesh at 20 ms slots, shared by all video including relays. Six drones all sending video through relays at the same time will not fit; streams on request is the answer, not a workaround.
- **Clock error per hop:** to be measured. If stratum 3 drifts past the 1 ms gap, either raise `--gap-us` or limit relays to 2 hops.
- **Latency:** up to one slot per hop (20 ms at default), plus encoding.
- **Takeover time:** about 10 + 5 x id slots (0.2 s to 0.8 s at 20 ms) before a new master leads. During that time nodes keep hopping on their last fit, so links survive.
- **No authentication:** the seed hides the hop pattern but anybody can inject frames. A per-frame tag (SipHash with the seed as key, 8 bytes) would be cheap to add later.
- **Legal:** 5 GHz channel choice and power must match local rules (149-165 has tight limits in Europe; 52-140 is DFS).

## 12. Build order

| phase | content | test |
|---|---|---|
| 1 | 7-node turn grid, `--node K`, every node accepts every node's frames; frame format v2 | 3 nodes on a bench, all hear all, traces per node |
| 2 | stratum and relayed beacons; master takeover and cluster merge | node 3 out of range of node 0, locks through node 1; kill the master |
| 3 | flooded positions and PPRZ telemetry with ttl | Paparazzi on the ground sees a drone that is 2 hops away |
| 4 | neighbour table, distance to sink, `via` routing for video, stream requests | relayed video from a 2-hop drone |
| 5 | load-based turn plan (extra pool) | 2 relayed streams at once, delivery in traces |
| 6 | TAP + batman-adv for IP | ssh to a 2-hop drone |

Each phase is a separate program version; the existing programs stay unchanged.
