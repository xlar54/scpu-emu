# Diagnostic patches kept out of the release tree

`mario-hudq-k546-k549.patch` — the Mario HUD/VSP scheduler diagnostics removed for r0.4
(K551). Re-apply with `git apply Tools/diag-patches/mario-hudq-k546-k549.patch` on a tree
close to K551. It adds:

- `hudq:` lines in `vsptrace-e18.txt`: at every VSP `DEC $D011` (1 MHz), whether bytes in
  the first 160 of the live screen matrix are still queued, and what the frame scheduler
  did since the previous DEC (slices, gate reasons, flush calls/bytes, border approach).
- Per-miss list of why each flush opportunity ended (`line:reason`, codes in the patch).
- A histogram of turbo `$D011`/`$D012` reads per guest run (host runner print).
