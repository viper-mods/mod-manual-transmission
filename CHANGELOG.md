# Changelog

## v0.4.1

- Auto-Clutch While Armed: clutch input is now ignored completely while armed. The armed state
  lasts 1.5 s after the last weapon check, holding drive-by aim (LB / right mouse) counts as
  armed at 60 Hz, and a clutch press held during an armed moment stays ignored until it is
  released. RB/R1 fire no longer opens the clutch.
- Neutral / clutch-in: the throttle sent to the game is 0 again (the 0.3.4 behaviour), which
  fixes the forward creep on throttle in Neutral that 0.4.0 introduced. The tachometer and engine
  sound still free-rev. The 0.4.0 attempt to bring back exhaust pops and roll-coal in Neutral is
  reverted; that is not solved yet.
- Automatic mode: the selector order is now P R N D 2 1, one position per press (shift up moves
  toward 1, shift down toward P). In 2 the gearbox stays in 1st and 2nd, in 1 it stays in 1st,
  and D shifts on its own. Both ranges are clamped before and after the game's gearbox update.
  The HUD shows the selector position (P/R/N/D/2/1) at 60 Hz instead of the gear the gearbox is in.
