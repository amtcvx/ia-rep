# Bench results

Two hosts, RTL8812AU on each, ~4 Mbit/s H.265 RTP, 20 ms slots. Reproduce any row with
`tools/trace_analyze.py traces/runN` (or several runs at once for this summary).

| Run | Channels | Change vs previous | Delivered | Notes |
|---|---|---|---|---|
| 1 | 149,153,157,161,165 | first trace, 5.7 s, ball pattern | 78.9% | 161 worst (53%) |
| 2 | 149,153,157,165 | 161 dropped, 137 s | 80.1% | loss at slot start: delivery rose with slow air retune (77% → 88%) |
| 3 | same | ground `--lead-us 1000` | 87.6% | retune-time dependence gone; 157 worst (79%) |
| 4 | 36,149,153,165 | 157 → 36 | 88.8% | first 10 s at 66% (startup) |
| 5 | same | startup fix (prewarm, drop stale UDP, snap clock fit) | 94.6% | first 10 s at 94%, no lost sync |
| 6 | 36,40,44,149 | 153/165 → 40/44 | 97.9% | slow air switches (≥3 ms) and 17-frame bursts still lossy |
| 7 | same | air `--guard-us 2500` | 99.0% | 30 s only |
| 8 | mismatched | air on old defaults, ground on new | 6.5% | invalid: different channel lists |
| 9 | 36,40,44,149 | defaults, 132 s | **97.9%** | steady 97–99% per 10 s; the reference run |
| 10 | same | ground `DEVOURER_RX_KEEP_CORRUPTED=1` | 94.3% | 23% of missing frames arrive corrupted, 77% never heard; the flag itself may cost ~3% |

## What we learned
- **Sync**: markers are stamped when a frame is built, not when it airs, so the ground's slot
  edge lags. `--lead-us 1000` (ground) and `--guard-us 2500` (air) fix it; both are defaults now.
- **Startup**: cold `FastRetune` (~45 ms), a stale UDP backlog and slow clock slewing cost the
  first ~10 s. Fixed in code.
- **Channels**: 153/157/161/165 were consistently worse at this location; 36/40/44/149 clean.
- **Remaining ~2%**: scattered 1–2 frame losses, mostly frames never heard (collisions /
  interference), not sync. No FEC by design; video uses all-intra or intra-refresh H.265.
- **Air retune outliers**: ~1 hop in 4 takes 3–10 ms on the air side (median 0.4 ms).
