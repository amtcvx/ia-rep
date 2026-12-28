# Roadmap

Ideas for the next steps, roughly in order of value. Tracked as GitHub issues.

1. **Detect channel-list / seed mismatch.** The marker fingerprint covers only the seed. Put a
   hash of `--channels` + `--slot-ms` in the link header so the ground prints a clear error
   instead of silently scanning (run 8).
2. **Pause TX before each retune (air).** Air `switch_us` has 3–10 ms outliers, likely
   `FastRetune` waiting behind in-flight bulk-OUT URBs. Stop submitting ~guard before the edge
   and measure whether the outliers go away.
3. **Per-frame timing in the trace.** Optional `--trace-frames` with the RX time and slot
   phase of every frame, to see exactly where in the slot losses happen.
4. **Adaptive hopset.** Drop channels whose delivery falls (and probe them back), using
   devourer's `hopset/` code (authenticated commits from the air, proposals from the ground).
5. **Uplink.** First step done: `fpv_ssh` (TUN, IP both ways, for ssh). Next: MAVLink / RC /
   hopset feedback over it, and a reserved uplink window per slot if contention shows in traces.
6. **Run as a service.** Done: `config/systemd/fpv@.service` (`fpv@air` / `fpv@ground`, options in
   `/etc/fpv/<side>.conf`) + `fpv-camera.service`. Left: a ground player unit.
7. **Rate / power tuning.** Sweep `--rate` (MCS1..MCS4) and TX power against delivery with the
   trace tool.

8. **Drone mesh.** Drones connected to each other and to the ground, multi-hop, works without
   the ground, everything on 2.4 + 5 GHz. Design in [MESH.md](MESH.md) (not coded yet).
