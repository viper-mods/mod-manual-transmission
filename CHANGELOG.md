# Changelog

## v0.4.23-beta.2

- Reverted the traffic experiment of 0.4.23-beta.1, moved to its own mod, Patient Traffic. This
  beta is exactly 0.4.22.

## v0.4.23-beta.1

- **New (beta): Patient Traffic Behind You** (menu: Traffic (beta), off by default). AI cars that
  queue behind your stopped car now wait there the way they wait behind another AI car at a red
  light, a stop sign or in a jam, instead of pulling around you or nudging into your bumper.
  Why the game does it: an AI driver blocked by a slow car only waits when that car's own driving
  AI says it is waiting in the junction queue, and the player's car has no driving AI, so to the
  cars behind you are always an obstruction. The mod gives the cars in your lane behind you (up
  to 30 m back, up to 8 cars) the game's own short "brake and hold" order twice a second while you
  are stopped; their own driving task is left alone and they move off about a second after you
  do. Players' cars and cars a mission or another mod owns are never touched.
- **Their Patience** (30 s / 1 min / 2 min / 5 min / No limit, default 1 min): after that long
  stopped, the cars behind may go around after all, so a car left standing in a lane does not
  block the road forever.
- Works with the gearbox switched off too, so it can be used on its own.

## v0.4.22

- **New: Direct Cross-Mod Wheel, H-Pattern Shifter & Analog Clutch API (`m.export`).**
  Exposes clean inter-mod bus exports under `viper-manual-transmission` so steering wheel mods
  (including **Universal Wheel & Pedals v0.1.3+**) can drive shifting, H-pattern gates, analog
  clutch slip, mode toggling, and truck range/splitter directly — without requiring any controller
  preset or causing double-shifting:
  - `shift_up()` / `shift_down()` -> `(gear, ok)`: sequential paddle shifts respecting Manual
    Clutch grind checks, Automatic P/R/N/D/2/1 selector, and frame-0 physics publishing.
  - `set_gear(gear)` -> `(gear, ok)`: direct H-pattern shifter gate selection (`-1` = Reverse,
    `0` = Neutral, `1..=8` = forward gears; skips paddle debounce so rapid `1 -> N -> 2` physical
    gate transitions never drop into Neutral).
  - `set_clutch(amount)` -> `(engaged, disengaged)`: analog clutch pedal (`0.0` = released to
    `1.0` = floored) with progressive slip across the bite point (`10%–70%`), shift-ready
    threshold (`55%`), full disengagement/free-revving (`70%+`), stall relief while feathering
    (`35%+`), and an automatic `500 ms` safety timeout so unloading a wheel mod can never leave the
    clutch stuck.
  - `toggle_mode()`, `toggle_range()`, `toggle_splitter()`, and `get_state()`.
  - 100% backwards-compatible with all existing keyboard and controller users.

## v0.4.21

- **New: automatic per-vehicle Jake Brake fit (`Auto (Per Car)`, now the default).** The Jake
  Brake now follows the same per-vehicle assignment system as Range / Splitter:
  - Every heavy truck fitted with a Splitter or Range + Splitter by default (**Packer, Hauler,
    Biff, Rubble, Guardian TX2, and '81 Phantom Custom**) now comes with the Jake Brake enabled by
    default at **Medium** strength.
  - Regular road cars and off-roaders do not have a Jake Brake until you install one (or switch
    **Gearbox & Shifting -> Jake Brake** to **Always On** to force it globally, or **Off** to
    disable it globally).
  - **Gearbox & Shifting -> Jake Brake Strength** (`Light / Medium / Strong`, default `Medium`)
    lets you tune the braking force independently of the per-car policy. Config:
    `[mod] mt_jake_policy = "auto" | "off" | "always"` and
    `[mod] mt_jake_brake = "off" | "light" | "medium" | "strong"`.
  - Verified in game: Packer (`FQ792M`) and '81 Phantom Custom (`BN729Q`) start with Jake Brake
    active (`Medium`), while Sandking XL (`FP494P`), Banshee (`HB277F`), and Comet S2 (`HD578I`)
    start with Jake Brake off.
- **New: buy & install a Jake Brake per car (Gearbox & Shifting -> Buy Gearbox / Jake Upgrade).**
  **Install Jake Brake (`$2,000`)** deducts wallet cash and saves the upgrade per car by model +
  license plate (`mt.jake_car.<model>:<plate>` in `store.txt`), surviving save/load and vehicle
  re-streaming, with a free **Remove Jake Brake** option to return a car to its stock fit.
  Verified in game: Comet S2 (`HD578I`) did not Jake-brake on a 16.4 m/s runway coast before
  purchase; after buying Jake Brake (`$2,000`, verified cash deduction `$5,000 -> $3,000` on
  subsequent Range buy), the same car engaged Jake Brake (`16.4 -> 5.8 m/s` over 2,805 ms with
  10 exhaust pops), Banshee (`HB277F`) stayed off, and re-entering `HD578I` restored its saved
  Jake Brake.

## v0.4.20

- **New: automatic per-vehicle Range / Splitter fit (`Auto (Per Car)`, now the default mode).**
  Instead of turning Range / Splitter on globally for every car, the mod now fits the right
  gearbox to each vehicle out of the box (and you can still override it globally to Off / Range /
  Splitter / Range + Splitter at any time in Gearbox & Shifting -> Range / Splitter or with the
  Range Mode key `Y`):
  - **Range box (High / Low)** by default on off-roaders and pickups (every vehicle with the
    game's Off-Road Vehicle or Pickup type label, plus dedicated 4x4 SUVs: Kamacho, Mesa, '82
    Crawler, '95 Hellion, Dubsta, '70 Riata, and '92 Patriot).
  - **Splitter** by default on heavy trucks: Packer, Hauler, Biff, Rubble, and Guardian TX2.
  - **Range + Splitter** by default on the '81 Phantom Custom.
  - **Stock (Off)** on regular road cars until you buy an upgrade for that car.
  - Verified in game: Sandking XL and Kamacho start with Range, Packer with Splitter, '81 Phantom
    Custom with Range + Splitter, and Banshee / Comet S2 with Stock.
- **New: buy & install gearbox upgrades per car (Gearbox & Shifting -> Buy Gearbox Upgrade).**
  Range (`$2,500`), Splitter (`$3,500`), and Range + Splitter (`$5,000`, with credit for an
  already-fitted Range or Splitter) can be bought with in-game wallet cash and are saved per car by
  model + license plate in `store.txt`, surviving save/load and vehicle re-streaming. Two cars of
  the same model keep separate upgrades; you can also remove a purchased upgrade to return a car
  to its stock fit. Verified in game: bought Range (`$2,500`) and upgraded to Range + Splitter
  (`+$2,500` credit, cash deducted `$10,000 -> $7,500 -> $5,000`) on one Banshee (`CR511X`),
  confirmed a second Banshee (`DP557B`) stayed Stock, and confirmed re-entering `CR511X` restored
  its saved Range + Splitter.
- **Fixed: Jake brake on/off flicker around the rev threshold.** Added rev hysteresis: the Jake
  brake now engages at or above 30% revs and stays smoothly engaged down to 24% revs instead of
  toggling on and off near the cutoff.
- **Improved: louder, layered Jake brake backfire.** While the Jake brake is working, the mod now
  triggers the engine's backfire one-shot directly with `+12 dB` requested volume and 2x layered
  shots every 420 ms (past the stock 1-per-second cooldown), with automatic fallback to the stock
  trigger if signatures ever differ. Measured in game (Comet S2, 1st gear, Strong): one clean
  2,541 ms Jake brake pull from 16.4 down to 5.6 m/s (`4.23 m/s^2` total, `2.55 m/s^2` from the
  Jake brake) with 10 boosted layered exhaust pops and zero flicker.
- **Fixed: keyboard inputs leaking while a mod menu is open.** All Manual Transmission keyboard
  actions (shifting, clutch, Neutral, range/splitter, mode cycling) and raw keyboard throttle/shift
  reads are now blocked whenever Manual Transmission's menu or any other VIper mod menu is open,
  and cached throttle/brake/handbrake state is cleared while menus are open.

## v0.4.19

- **Fixed: the range box had High and Low the wrong way round.** In High the car barely moved:
  High continued past your top gear (H1 sat one step above the top Low gear). Now **High is your
  car's normal gearing** and **Low puts a 2.25:1 reduction on every forward gear**, like a 4x4's low
  range: shorter gears, 2.25x the pulling torque, and about 44% of the top speed in each gear.
  Measured in game (Comet, 1st gear at the limiter): Range off 15.9 m/s, High 15.3-15.4 m/s, Low
  7.1 m/s. A car (and a range switched back on) starts in High. The splitter is unchanged: half a
  gear step, in High and in Low. The HUD shows `H3` / `L3` / `4+` / `L4+` as before.
- **New: a key to cycle Range / Splitter** (Off -> Range -> Splitter -> Range + Splitter -> Off),
  with a notification of the new mode. The `range_mode` action is on **Y** by default (rebind it in
  VIper -> Key Bindings, `[keys] range_mode = "Y"`). On a controller, pick a button under Controller
  Buttons -> Range Mode Button (Off by default; D-Pad Down, or D-Pad Left / Right when the range or
  splitter isn't on them). It works with Range / Splitter off too, so one press turns it on. Config:
  `[mod] mt_range_mode_pad = "dpad down"`.
- The range / splitter / mode buttons also read the game's own pad devices now (as the mod menus
  do), so D-pad taps register on setups where XInput alone missed them.
- **New: Jake Brake** (Gearbox & Shifting, **off by default**: Off / Light / Medium / Strong). A
  truck-style compression brake: when you lift off the throttle in gear with the clutch out, above
  about a third of the rev range, it slows the car every physics frame, strongest at high revs and in
  low gears (downshift to brake harder), fading out below about 11 km/h. It stacks with Engine
  Braking. Measured in game (Comet, 1st gear, 15 m/s down to 7 m/s): Medium took 1.43 m/s^2 off on
  top of the car's own 1.89 m/s^2, Strong 1.67 m/s^2 (3.3 m/s^2 in all, about twice the car alone);
  with it off nothing changes. Config: `[mod] mt_jake_brake = "off" | "light" | "medium" |
  "strong"`.
- **Jake Brake Sound** (Sound & Effects, on): while the Jake brake works, the game's exhaust
  backfire pops about once a second. The game has no engine-brake sound of its own: its engine
  one-shot sound only has backfire, exhaust pop, upshift, downshift and rev limiter variants, and
  it plays at most one per second.
- Tested from a cold game launch four times (the mod hooks the gearbox on every start).

## v0.4.18

- **Fixed: Manual Transmission didn't start when the game loaded with the player hurt** (no HUD,
  stock gearbox, and switching it off and on in the menu didn't help). The mod only drove while
  the game reported the player as fully healthy; at low health the game reports a "hurt" state
  (still alive and driving), and the mod read that as dying and left every car to the game until
  the health came back up (for example after loading another save). Hurt now counts as alive
  (measured in game: with 200 max health the game reports hurt from about 45 down, badly hurt
  around 10, and the mod now drives through both); the mod still lets go when the
  player is downed, dying or dead. This check is as old as the mod (0.4.16 had it too); 0.4.17's
  new log line is what showed it ("left to the game: the player is dying or dead").
- Nothing else changed: same code and VIper build as 0.4.17.

## v0.4.17

- **Fixed: 0.4.15 crashed the game on the first gear change** (access violation a few seconds
  after the first shift, with Range / Splitter off too). The HUD resized its gear text through
  a text-format call that the game's Scaleform does not support, so every label change crashed
  it. The HUD now keeps three ready-made gear labels (normal, two-character and
  three-character) and only swaps which one shows; nothing about the HUD's format changes while
  driving. (0.4.16 was a rollback to the 0.4.14 code while this was found.)
- **Range / Splitter is back (truck-style gearbox), off by default.** Turn it on under Gearbox &
  Shifting -> Range / Splitter (Range, Splitter, or Range + Splitter).
  - **Range:** L (keyboard) or a tap of D-pad Left (controller) switches between Low and High.
    Low is your car's own gears; High is the same gears again, continuing past top gear, so a
    six-speed becomes twelve. With Manual Clutch the range only changes with the clutch in or in
    Neutral (otherwise GRIND), unless "Range Shift Without Clutch" is on. Holding D-pad Left
    still opens the vehicle menu.
  - **Splitter:** K or D-pad Right splits every gear into a low and a high half (the high half
    sits halfway to the next gear). It needs no clutch.
  - The HUD shows the range and split: `L3`, `H5`, `4+`, `H4+`. A new car starts in Low with the
    split low. Reverse, Neutral and Automatic mode are unchanged.
  - The `range` and `splitter` keys are VIper actions now, like the shift keys: rebind them in
    VIper -> Key Bindings (`[keys] range = "L"`, `splitter = "K"`). The controller buttons are in
    Controller Buttons (Range Button / Splitter Button: D-Pad Left, Right or Down, or Off).
  - The settings can also be set in `viper.toml` or `mods\viper_manual_transmission.toml`, and
    edits apply within two seconds while the game runs: `[mod] mt_range_splitter = "off" |
    "range" | "splitter" | "both"`, `mt_range_without_clutch = true`, `mt_range_pad` /
    `mt_splitter_pad = "dpad left" | "dpad right" | "dpad down" | "off"`.
- With Range / Splitter off the gearbox works as in 0.4.14.
- **Fixed: Manual Transmission could switch itself off mid-session** (the gear HUD gone, the car
  back to the game's own gearbox, and turning the mod off and on in the menu didn't bring it
  back). The drive loop is now watched: if it stops running while the mod is on, it is restarted
  within about two seconds, and opening the menu or switching the mod back on re-arms everything
  (the gearbox hook, the car you sit in, the loop).
- The log now says why a car is left to the game (a cutscene, not the driver, an electric or
  single-speed drive, ...), when the drive loop is restarted, and when the gearbox hook stops being
  called. Debug -> Status shows the reason too. If it still happens, the log tells us why.

## v0.4.16

- Rolled back to the 0.4.14 code: 0.4.15 (Range / Splitter) crashed the game on the first gear shift for a tester. Range / Splitter comes back once the crash is found and fixed.

## v0.4.14

- **L3 + R3 is now a hold.** Hold both sticks in for about 0.6 s to open or close the menu. A
  short L3 + R3 is left to the game (focus mode), and once the hold fires, the game's controls
  stay blocked until both sticks are let go, so focus mode no longer toggles with the menu. The
  time can be changed with `pad_menu_hold_ms` under `[viper]`.
- **No more double inputs in the menu.** One press of a button or key now does one thing, also
  with a DualSense under LARP and with the keyboard (Backspace / Enter / arrows no longer count
  again through LARP's keyboard pad, which could close the menu or trigger a second option).
- Built on VIper ac1a9aae.

## v0.4.13

- **L3 + R3 opens the menu again next to other mods.** With mods built on an older VIper (for
  example Aircraft Tools or the PlayStation controller mod before their next update), the chord
  could do nothing: an older mod that can't see a native DualSense took over the "VIper Mods"
  list. The newest mod now owns the chord and the list, and older mods' menus still open from it
  and can be driven with the DualSense.
- **No more phone or slaps behind a menu.** While any mod menu is open (this one or another mod's),
  every game control is blocked, not just a list of names: D-pad up no longer opens the phone and
  Circle / B no longer punches, also when backing out of a menu with it held.
- Built on VIper 707533a1.

## v0.4.12

- **The controller menu works with a native DualSense** (also under LARP, with no DS4Windows):
  L3 + R3 opens the menu and the D-pad / Cross / Circle / L1 / R1 move through it. The menu now
  reads the pad from the game itself, whatever way the runtime hands it the controller.
- **Backing out of the menu with the keyboard no longer punches.** Keys and buttons that work the
  menu (arrows, Enter, Esc, Backspace, the menu key, D-pad, A / Cross, B / Circle) keep the game's
  controls blocked until you let go of them, so the press that closes the menu never reaches the
  game as a punch or the pause menu.
- The mod's log gets one `pad sources:` line each time the menu opens (what each controller source
  reads), to send along with a controller problem. Built on VIper 8cfe8347.

## v0.4.11

- **Menu grouped into sub-menus.** The main page has the Manual Transmission switch and six groups:
  Gearbox & Shifting (transmission mode, starting gear, rev limiter, shift throttle cut, engine
  braking, keyboard preset), Clutch (clutch mode, auto-clutch while armed, creep, bite / launch,
  stall), Controller Buttons (shift preset, controller clutch), Sound & Effects (exhaust pops, roll
  coal, smoke intensity), HUD / Tachometer (gear & RPM HUD, speed units) and Debug (reset to
  Neutral, control logging, a live status line). Every setting and its saved value is unchanged.
- **The menu works with a controller** (Xbox or DualSense): hold both sticks in (L3 + R3) to open
  it (with other mods' menus installed, pick Manual Transmission from the VIper Mods list), D-pad or
  left stick to move, A / Cross to change a setting or open a group, B / Circle to go back and
  close, LB / RB (L1 / R1) to page. Your shift and clutch buttons do nothing in the game while the
  menu is open. Built on VIper aa18256e.
- Debug: "Log Controls" writes which game controls read as held to the mod's log (the same as
  `probe_controls = true`, now switchable in game; off at the next start).

## v0.4.10

- **Load-based roll coal.** The exhaust smoke now follows engine load in every situation, not
  only while free-revving. The mod works out load each physics step from your real throttle, the
  revs, the gear (lower gears pull harder), and how hard the car is being asked to accelerate
  (measured acceleration plus the slope). Hard acceleration, launches and uphill pulls give lots
  of smoke; light cruising gives little or none; lifting off clears it at once. Free-revving in
  Neutral or with the clutch in works as in 0.4.9. Vehicles whose smoke only fires on a slipping
  clutch also smoke under high load. Only the exhaust smoke gets this value: the car's own throttle,
  and so its driving, is unchanged. Which vehicles can smoke still comes from the game's vehicle
  effect data.
- Menu: "Roll Coal" is now Off / Free-rev only / Load-based (default). Free-rev only is the 0.4.9
  behaviour; Off leaves the game's own smoke. A 0.4.9 setting of Off stays Off.
- Menu: "Smoke Intensity" (25% to 200%, default 100%) scales the smoke; above 100% full smoke comes
  at a lower load.
- Log: the `free-rev release` line also shows the peak load (`load=`), and while the smoke is active
  a `smoke load=` line about once a second shows the load, the smoke value, the real throttle,
  revs, gear, acceleration demand, slope, clutch and how often the effect read it.

## v0.4.9

- **Roll coal in Neutral and with the clutch in.** The game's exhaust smoke reads the throttle
  from the car's accelerate channel, which the mod holds at 0 while you free-rev so the car does
  not creep. Now only the exhaust smoke gets your throttle while you free-rev in Neutral or with
  the clutch in; the car still sees 0 and does not creep. Some vehicles' smoke only fires on a
  slipping clutch under hard throttle (a clutch-drop launch); for those the smoke is also told the
  clutch is slipping while you rev. How much smoke, and which vehicles have it, comes from the
  game's own vehicle effect data. Menu toggle: "Roll Coal (black smoke)" (on by default).
- Log: the `free-rev release` line also shows the throttle the exhaust smoke got
  (`smoke_throttle=`), how often it read it for your car (`smoke_reads=`), how often it was told
  the clutch slips (`smoke_slip=`), and whether the smoke hook and the toggle are on.

## v0.4.8

- **Engine sound follows the free-rev in Neutral and with the clutch in.** The game's engine sound
  reads its throttle from the car's accelerate channel, which the mod holds at 0 there so the car
  does not creep. Only the engine sound now gets your throttle while you free-rev; the car itself
  still sees 0 and does not creep. Nothing changes in gear.
- **Exhaust pops on lift-off.** Lifting off the throttle at high revs (about half the rev range or
  more) while free-revving in Neutral or with the clutch in plays the game's own exhaust backfire,
  at most about once a second. Menu toggle: "Exhaust Pops in Neutral / Clutch-In" (on by default).
- Log: the `free-rev release` line also shows the throttle the engine sound got
  (`engine_sound_throttle=`), and each pop writes a `free-rev pop` line.

## v0.4.7

- **L3 is no longer a controller clutch choice.** L3 reaches the mod only as the horn action, which
  also fires nitrous, so an L3 clutch always cost nitrous. The Controller Clutch setting now cycles
  Off, L1/LB and R1/RB. If your saved clutch button was L3, it switches to R1/RB once: the mod
  logs it and shows a notice the first time you play.
- The horn-suppression path and the extra L3 actions the clutch read are gone, so the horn and
  nitrous on L3 are never touched by the mod's clutch.

## v0.4.6

- **Fix: R1 (or L1) as the clutch never opens the clutch while armed.** With Auto-Clutch While
  Armed off, the armed state was ignored completely, so a drive-by shot on R1 opened the clutch.
  R1 fires and L1 aims while you hold a weapon, so with either as the clutch button every clutch
  press that starts while armed (weapon in hand, 1.5 s after it, or L1 aim and 0.3 s after
  letting go) is now ignored until released, whatever the setting. With the setting off, Shift,
  your clutch key and an L3 clutch still work while armed.
- **Fix: the engine free-revs in Neutral and with the clutch in on a native DualSense.** The mod
  turns the game's accelerate action off there (so the car does not creep) and read the throttle
  only from that action, so it saw none. It now also reads R2 from the other game actions R2
  drives in a car, which the mod leaves alone. The car still does not creep.
- **Fix: L3 as the clutch on a native DualSense.** L3 reaches the mod only as the horn action, and
  the mod turned the horn off while L3 was the clutch, which also hid every L3 press. The horn now
  stays on in that case, so L3 works as the clutch but also sounds the horn (and fires nitrous)
  while held. With an Xbox pad, or a mod that passes the DualSense buttons to VIper, the horn is
  still muted while L3 is the clutch.
- Log: each clutch press line now shows the combined armed state and what blocked the press
  (`armed=`, `aim_grace=`, `weapon_btn=`, `blocked=`), which key triggered a keyboard press
  (`shift=`, `bound=`, `key_src=`), and each throttle press in Neutral / clutch-in adds a
  `free-rev throttle` line with every throttle source and a `free-rev release` line with the peak RPM.

## v0.4.5

- **Fix: R1 (RB) as the controller clutch now works on a native DualSense.** In a car the game
  reports R1 only as the drive-by fire action, which the mod did not read, so without the
  Keyboard & Mouse mod (or an Xbox pad) no R1 clutch press was ever seen. The clutch button is now
  read from every action it drives in a vehicle (L1: also the held L1 action that lasts the whole
  press, since the aim action drops out about a second in).
- **Fix: Auto-Clutch While Armed with R1 as the clutch.** While L1 is held the game reports no R1
  at all, so an R1 press held through a drive-by aim showed up as a new press the moment L1 was
  let go and opened the clutch. Aim now stays armed for 0.3 s after L1 is released, so that press
  counts as started while armed and stays ignored until R1 is released.
- The clutch-press trace line's `frontend=` field is now `game=` (any game action of the clutch
  button). The log file is `mods\viper-manual-transmission.log` in the game folder.
- The startup log line shows the real mod version.

## v0.4.4

- **Fix: no more crash when the menu opens.** The previous release was built on a VIper menu change (text that shrinks to fit) that made the game crash with a "device removed" error whenever this mod's menu opened. The menu is back to the VIper 0.2.24 one; your keys and settings are kept (VIper 8711262f).

## v0.4.3

- Built on VIper framework 9d713180: menu text that is too long now shrinks, then ends in "…".
- No change to what the mod does or to its keys.

## v0.4.2

- PlayStation controllers: with DualSense Options running, the menu names the controller buttons
  the PlayStation way (Circle / Square, L1 / R1, L3, Triangle), and the Xbox way (B / X, LB / RB,
  LS, Y) otherwise.
- Auto-Clutch While Armed on a native DualSense: L1 drive-by aim now counts as armed from every
  input the mod can see (both in-vehicle aim actions, the menu L1 action and the raw pad), not
  only from the vehicle aim action, so it no longer depends on the Keyboard & Mouse mod
  publishing the DualSense buttons. The game's aim camera also counts as armed.
- Clutch-press trace: each clutch press writes one line to the VIper log
  (`manual-transmission: clutch press #N: ...`) with the input that triggered it and the armed
  state at that moment, so a report of the clutch opening while armed shows the cause.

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
