//! v0.4.15: truck-style range box and splitter.
//!
//! Both sit on top of the game's own gear ratios, as one multiplier on the effective ratio the
//! gearbox hook writes (`ratios[gear] * final_drive`):
//!
//! * Range box (v0.4.19, like a 4x4 transfer case): high range is the car's own (stock) gearing;
//!   low range puts a fixed [`LOW_RANGE_REDUCTION`] (2.25:1) in front of every forward gear:
//!   shorter gears, 2.25x the pulling torque, and 1 / 2.25 of the top speed in each gear. (0.4.15
//!   to 0.4.18 had it the other way round: low was the stock box and high continued past top gear,
//!   so the car barely moved in high.)
//! * Splitter: the high half of a gear is half a gear step taller (the square root of the average
//!   step), so it sits between gear k and k+1.
//!
//! Reverse, Neutral and the automatic selector never use either. Everything here is pure or works
//! on the atomics below, so it can run on the physics thread and the home thread alike.

use alloc::format;
use alloc::string::String;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicU8, Ordering};

use viper_rt::config::Config;

/// `mt_range_splitter` effective mode bits (`0..=3`: Off, Range, Splitter, Both).
pub const RS_RANGE: u8 = 1;
pub const RS_SPLIT: u8 = 2;
pub const RS_BOTH: u8 = RS_RANGE | RS_SPLIT;
/// v0.4.20 policy value: per-vehicle default fit + purchased per-car upgrades.
pub const RS_AUTO: u8 = 4;

/// `CVehicleModelInfo + 0x120` vehicle-type text label hashes (verified from `Pool::VehicleModels`).
pub const VEH_TYPE_LABEL_OFF: usize = 0x120;
/// `engine::text(0xC1CB_CC50)` == `"Off-Road Vehicle"`.
pub const VEH_TYPE_OFFROAD: u32 = 0xC1CB_CC50;
/// `engine::text(0x0429_48DD)` == `"Pickup"`.
pub const VEH_TYPE_PICKUP: u32 = 0x0429_48DD;

/// v0.4.20 default fit: JoBuilt '81 Phantom Custom gets Range + Splitter.
pub const MODEL_PHANTOM: u64 = 0xEFA1_6C1F_C306_C197;
/// v0.4.20 default fit: heavy trucks that come with a Splitter from the factory.
pub const SPLITTER_TRUCK_MODELS: &[u64] = &[
    0xD9DF_B2A3_3DCC_6CD0, // MTL Packer
    0xA2D9_8D0B_FF75_BABB, // Cartright Hauler
    0xDDEF_8843_112B_2F92, // Cartright Biff
    0xA8E5_B3B7_5595_F855, // JoBuilt Rubble
    0xA3BA_78A1_19B7_3731, // Vapid Guardian TX2
];
/// v0.4.20 default fit: dedicated 4x4 / off-road vehicles whose `+0x120` type label is `"Car"` or
/// `"Military"` rather than `"Off-Road Vehicle"` or `"Pickup"`.
pub const OFFROAD_4X4_MODELS: &[u64] = &[
    0x42DC_813E_B4C3_3611, // Canis Kamacho
    0xBFB1_B6CF_400D_352A, // Canis Mesa
    0xAEBB_E86D_FF3F_AC68, // Canis '82 Crawler
    0xFDF0_D712_CD97_F52C, // Annis '95 Hellion
    0x2E0B_7176_D197_8A5C, // Benefactor Dubsta
    0xFD9F_B602_2CD2_E727, // Vapid '70 Riata
    0x4F97_3E5E_2320_1EB3, // Mammoth '92 Patriot
];

/// v0.4.20 shop prices (in-game cash) for installing a gearbox upgrade on the current vehicle.
pub const PRICE_RANGE: u32 = 2_500;
pub const PRICE_SPLITTER: u32 = 3_500;
pub const PRICE_BOTH: u32 = 5_000;
/// v0.4.21 shop price (in-game cash) for installing a Jake brake on a vehicle without one by default.
pub const PRICE_JAKE_BRAKE: u32 = 2_000;

/// Store key prefix for per-vehicle purchased gearbox upgrades (`mt.car.<key> = 1|2|3`).
pub const CAR_STORE_PREFIX: &str = "mt.car.";
/// v0.4.21 store key prefix for per-vehicle purchased Jake brake (`mt.jake_car.<key> = 1`).
pub const JAKE_CAR_STORE_PREFIX: &str = "mt.jake_car.";

/// v0.4.21 Jake brake availability policy:
/// - `JAKE_POLICY_OFF` (0): disabled on every vehicle.
/// - `JAKE_POLICY_ALWAYS` (1): forced on for every vehicle.
/// - `JAKE_POLICY_AUTO` (2, default): factory trucks & Phantom + vehicles where Jake Brake was bought.
pub const JAKE_POLICY_OFF: u8 = 0;
pub const JAKE_POLICY_ALWAYS: u8 = 1;
pub const JAKE_POLICY_AUTO: u8 = 2;

/// Which parts are on (`RS_*` bits; 0 = the feature is off and nothing below changes anything).
pub static RS_MODE: AtomicU8 = AtomicU8::new(0);
/// High range (the car's stock gearing) selected; a new car starts in high.
pub static RS_HIGH: AtomicBool = AtomicBool::new(true);
/// Splitter in its high (taller) half.
pub static RS_SPLIT_HIGH: AtomicBool = AtomicBool::new(false);
/// Range changes allowed without the clutch (and in gear).
pub static RS_NO_CLUTCH: AtomicBool = AtomicBool::new(false);
/// Pad buttons ([`PadButton`] as u8).
pub static RS_RANGE_PAD: AtomicU8 = AtomicU8::new(PadButton::DpadLeft as u8);
pub static RS_SPLIT_PAD: AtomicU8 = AtomicU8::new(PadButton::DpadRight as u8);
/// v0.4.19: pad button that cycles the mode (Off -> Range -> Splitter -> Both); Off by default.
pub static RS_CYCLE_PAD: AtomicU8 = AtomicU8::new(PadButton::Off as u8);
/// Presses not yet handled by the home thread (each press counts once).
pub static RS_PENDING_RANGE: AtomicU32 = AtomicU32::new(0);
pub static RS_PENDING_SPLIT: AtomicU32 = AtomicU32::new(0);
/// v0.4.19: mode-cycle pad presses not yet handled by the home thread.
pub static RS_PENDING_CYCLE: AtomicU32 = AtomicU32::new(0);

// Edge-detection state, shared by whichever thread polls (only one does at a time: the physics
// hook while it runs, the home tick otherwise; the poll takes `RS_POLL_LOCK`).
static RS_POLL_LOCK: AtomicBool = AtomicBool::new(false);
static RS_HELD: AtomicU8 = AtomicU8::new(0);
static RS_RANGE_PAD_SINCE: AtomicU64 = AtomicU64::new(0);
static RS_SPLIT_PAD_SINCE: AtomicU64 = AtomicU64::new(0);
static RS_CYCLE_PAD_SINCE: AtomicU64 = AtomicU64::new(0);
static RS_SUPPRESS_RIGHT_UNTIL: AtomicU64 = AtomicU64::new(0);
static RS_SUPPRESS_DOWN_UNTIL: AtomicU64 = AtomicU64::new(0);

const HELD_RANGE_PAD: u8 = 4;
const HELD_SPLIT_PAD: u8 = 8;
const HELD_CYCLE_PAD: u8 = 16;

/// Keyboard defaults: L (range) and K (splitter). Plain keys no other store mod, VIper, the game's
/// driving keys or Keyboard and Mouse Settings use (Home / Delete / Insert are taken by VR,
/// Noclip and Epoch).
pub const DEFAULT_KEY_RANGE: &str = "L";
pub const DEFAULT_KEY_SPLITTER: &str = "K";
/// v0.4.19: the `range_mode` action (cycles Off / Range / Splitter / Both). Y: no game driving
/// key, Keyboard and Mouse Settings binding or store mod default uses it.
pub const DEFAULT_KEY_CYCLE: &str = "Y";

/// D-pad Left held this long opens the game's vehicle menu, so on D-pad Left the range / splitter
/// fires on the release of a shorter tap.
pub const TAP_MAX_MS: u64 = 350;
/// Radio / lights stay blocked this long after a bound D-pad button is let go.
const SUPPRESS_TAIL_MS: u64 = 250;

/// The usable step between neighbouring gears is kept in this band (a box with odd ratios, or a
/// two-speed, still gets a sensible range and split).
const STEP_MIN: f32 = 0.55;
const STEP_MAX: f32 = 0.92;
/// Step used when the box has one forward gear.
const STEP_SINGLE: f32 = 0.75;

/// v0.4.19: the low range's reduction on every forward gear (a typical 4x4 transfer case is
/// 2.0 to 2.7:1). Low range: 2.25x the wheel torque, 1 / 2.25 (44%) of the speed at the same revs.
pub const LOW_RANGE_REDUCTION: f32 = 2.25;

const XINPUT_DPAD_DOWN: u16 = 0x0002;
const XINPUT_DPAD_LEFT: u16 = 0x0004;
const XINPUT_DPAD_RIGHT: u16 = 0x0008;

/// Controller button for the range or the splitter.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum PadButton {
    Off = 0,
    DpadLeft = 1,
    DpadRight = 2,
    DpadDown = 3,
}

impl PadButton {
    pub fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::DpadLeft,
            2 => Self::DpadRight,
            3 => Self::DpadDown,
            _ => Self::Off,
        }
    }

    pub fn parse(s: &str) -> Option<Self> {
        let s = s.trim().trim_matches('"').to_ascii_lowercase().replace(['-', '_', ' '], "");
        Some(match s.as_str() {
            "off" | "none" => Self::Off,
            "dpadleft" | "left" => Self::DpadLeft,
            "dpadright" | "right" => Self::DpadRight,
            "dpaddown" | "down" => Self::DpadDown,
            _ => return None,
        })
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Off => "Off",
            Self::DpadLeft => "D-Pad Left (tap)",
            Self::DpadRight => "D-Pad Right",
            Self::DpadDown => "D-Pad Down",
        }
    }

    /// The next choice in the menu, skipping the other function's button and D-pad Down while the
    /// shift preset is D-pad Up / Down.
    pub fn next(self, other: Self, dpad_shift_preset: bool) -> Self {
        let mut b = self;
        for _ in 0..4 {
            b = Self::from_u8((b as u8 + 1) % 4);
            if b == Self::Off || (b != other && !(b == Self::DpadDown && dpad_shift_preset)) {
                return b;
            }
        }
        Self::Off
    }

    /// v0.4.19: the next choice for the mode-cycle button, skipping the range and splitter
    /// buttons and D-pad Down while the shift preset is D-pad Up / Down.
    pub fn next_avoiding(self, a: Self, b: Self, dpad_shift_preset: bool) -> Self {
        let mut c = self;
        for _ in 0..4 {
            c = Self::from_u8((c as u8 + 1) % 4);
            if c == Self::Off || (c != a && c != b && !(c == Self::DpadDown && dpad_shift_preset)) {
                return c;
            }
        }
        Self::Off
    }

    fn bit(self) -> u16 {
        match self {
            Self::Off => 0,
            Self::DpadLeft => XINPUT_DPAD_LEFT,
            Self::DpadRight => XINPUT_DPAD_RIGHT,
            Self::DpadDown => XINPUT_DPAD_DOWN,
        }
    }

    /// Fires on the release of a tap (D-pad Left: a hold is the vehicle menu) or on the press.
    fn tap_only(self) -> bool {
        self == Self::DpadLeft
    }
}

/// Menu / config label of a `RS_*` effective mode (`0..=3`).
pub fn mode_label(mode: u8) -> &'static str {
    match mode & RS_BOTH {
        RS_RANGE => "Range (High / Low)",
        RS_SPLIT => "Splitter",
        RS_BOTH => "Range + Splitter",
        _ => "Off",
    }
}

/// Short badge label for a car's fitted gearbox hardware.
pub fn fit_short_label(mode: u8) -> &'static str {
    match mode & RS_BOTH {
        RS_RANGE => "Range",
        RS_SPLIT => "Splitter",
        RS_BOTH => "Range + Splitter",
        _ => "Stock",
    }
}

/// v0.4.20 menu / config label of a range policy (`RS_AUTO` or explicit `0..=3`).
pub fn policy_label(policy: u8) -> &'static str {
    if policy == RS_AUTO {
        "Auto (Per Car)"
    } else {
        mode_label(policy)
    }
}

/// v0.4.20 menu / key cycle order: Auto (Per Car) -> Off -> Range -> Splitter -> Range + Splitter -> Auto.
pub fn next_policy(policy: u8) -> u8 {
    match policy {
        RS_AUTO => 0,
        0 => RS_RANGE,
        RS_RANGE => RS_SPLIT,
        RS_SPLIT => RS_BOTH,
        _ => RS_AUTO,
    }
}

/// The menu's next explicit mode: Off -> Range -> Splitter -> Range + Splitter -> Off.
#[cfg(test)]
pub fn next_mode(mode: u8) -> u8 {
    ((mode & RS_BOTH) + 1) % 4
}

/// `mt_range_splitter` from a config file (supports `"auto"` / `"per_car"` plus the explicit modes).
pub fn parse_mode(s: &str) -> Option<u8> {
    let s = s.trim().trim_matches('"').to_ascii_lowercase().replace(['-', '_', ' ', '+'], "");
    Some(match s.as_str() {
        "auto" | "default" | "percar" | "4" => RS_AUTO,
        "off" | "false" | "0" | "none" => 0,
        "range" | "1" => RS_RANGE,
        "splitter" | "split" | "2" => RS_SPLIT,
        "both" | "rangesplitter" | "on" | "true" | "3" => RS_BOTH,
        _ => return None,
    })
}

/// v0.4.20 default fit for a vehicle model:
/// - Phantom (`'81 Phantom Custom`) -> Range + Splitter (`RS_BOTH`)
/// - Packer, Hauler, Biff, Rubble, Guardian TX2 -> Splitter (`RS_SPLIT`)
/// - Off-Road Vehicles (`+0x120 == 0xC1CB_CC50`), Pickups (`+0x120 == 0x0429_48DD`), and dedicated
///   4x4s (Kamacho, Mesa, '82 Crawler, Hellion, Dubsta, '70 Riata, Patriot) -> Range (`RS_RANGE`)
/// - Everything else -> `0` (Stock / Off)
pub fn default_fit(model_hash: u64, veh_type_label: u32) -> u8 {
    if model_hash == MODEL_PHANTOM {
        return RS_BOTH;
    }
    if SPLITTER_TRUCK_MODELS.contains(&model_hash) {
        return RS_SPLIT;
    }
    if veh_type_label == VEH_TYPE_OFFROAD
        || veh_type_label == VEH_TYPE_PICKUP
        || OFFROAD_4X4_MODELS.contains(&model_hash)
    {
        return RS_RANGE;
    }
    0
}

/// Effective `RS_*` mode for the active car given the global policy, the car's factory default fit,
/// and any purchased/installed part for this car.
pub fn resolve_effective_mode(policy: u8, default_fit: u8, installed: Option<u8>) -> u8 {
    if policy == RS_AUTO {
        installed.unwrap_or(default_fit) & RS_BOTH
    } else {
        policy & RS_BOTH
    }
}

/// v0.4.21 default Jake brake fit: every vehicle fitted with a Splitter or Range + Splitter by
/// default (Packer, Hauler, Biff, Rubble, Guardian TX2, and '81 Phantom Custom) comes with a Jake
/// brake from the factory; all other vehicles do not until bought.
pub fn default_jake_fit(model_hash: u64) -> bool {
    model_hash == MODEL_PHANTOM || SPLITTER_TRUCK_MODELS.contains(&model_hash)
}

/// Menu / config label of a Jake brake policy (`JAKE_POLICY_*`).
pub fn jake_policy_label(policy: u8) -> &'static str {
    match policy {
        JAKE_POLICY_AUTO => "Auto (Per Car)",
        JAKE_POLICY_ALWAYS => "Always On",
        _ => "Off",
    }
}

/// Menu cycle order for Jake brake policy: Auto (Per Car) -> Off -> Always On -> Auto (Per Car).
pub fn next_jake_policy(policy: u8) -> u8 {
    match policy {
        JAKE_POLICY_AUTO => JAKE_POLICY_OFF,
        JAKE_POLICY_OFF => JAKE_POLICY_ALWAYS,
        _ => JAKE_POLICY_AUTO,
    }
}

/// Parses `[mod] mt_jake_policy` (`"auto" | "off" | "always"`).
pub fn parse_jake_policy(s: &str) -> Option<u8> {
    let s = s.trim().trim_matches('"').to_ascii_lowercase().replace(['-', '_', ' '], "");
    Some(match s.as_str() {
        "auto" | "default" | "percar" | "2" => JAKE_POLICY_AUTO,
        "off" | "false" | "none" | "0" => JAKE_POLICY_OFF,
        "always" | "alwayson" | "on" | "all" | "true" | "1" => JAKE_POLICY_ALWAYS,
        _ => return None,
    })
}

/// Whether the Jake brake is enabled on the active vehicle under the given policy, factory default
/// fit, and per-car purchased flag.
pub fn resolve_effective_jake(policy: u8, default_fit: bool, installed: Option<bool>) -> bool {
    match policy {
        JAKE_POLICY_AUTO => installed.unwrap_or(default_fit),
        JAKE_POLICY_ALWAYS => true,
        _ => false,
    }
}

/// Cost (in dollars) to install a Jake brake on a vehicle that currently has `currently_fitted`.
/// Returns `None` if already fitted (stock or purchased).
pub fn jake_upgrade_cost(currently_fitted: bool) -> Option<u32> {
    if currently_fitted {
        None
    } else {
        Some(PRICE_JAKE_BRAKE)
    }
}

/// Normalizes a raw 8-byte ASCII license plate buffer from the game into a clean uppercase token
/// (returns `None` if blank / unreadable / contains no alphanumeric characters).
pub fn normalize_plate(raw: &[u8]) -> Option<String> {
    let end = raw.iter().position(|&b| b == 0).unwrap_or(raw.len());
    let mut out = String::new();
    let mut has_alnum = false;
    for &b in &raw[..end] {
        if b.is_ascii_alphanumeric() {
            out.push((b as char).to_ascii_uppercase());
            has_alnum = true;
        } else if b == b'-' {
            out.push('-');
        } else if b == b' ' {
            // Collapse spaces out so leading/trailing/padding spaces never create duplicate keys.
        } else {
            return None;
        }
    }
    if has_alnum && out.len() <= 12 {
        Some(out)
    } else {
        None
    }
}

/// Persistent vehicle identity key for [`CAR_STORE_PREFIX`]: `<16-hex-model>:<PLATE>` when the car
/// has a readable plate, or `<16-hex-model>` for plateless vehicles (e.g. off-road buggies).
pub fn car_store_key(model_hash: u64, plate: Option<&str>) -> String {
    match plate.filter(|p| !p.is_empty()) {
        Some(p) => format!("{model_hash:016x}:{p}"),
        None => format!("{model_hash:016x}"),
    }
}

/// Cost (in dollars) to install `target` (`RS_RANGE`, `RS_SPLIT`, or `RS_BOTH`) on a vehicle that
/// currently has `current_fit` (`0..=3`). Returns `None` if already fitted or `target == 0`.
pub fn upgrade_cost(current_fit: u8, target: u8) -> Option<u32> {
    let cur = current_fit & RS_BOTH;
    let tgt = target & RS_BOTH;
    if tgt == 0 || cur == tgt {
        return None;
    }
    Some(match (cur, tgt) {
        (RS_RANGE, RS_BOTH) => PRICE_BOTH.saturating_sub(PRICE_RANGE),
        (RS_SPLIT, RS_BOTH) => PRICE_BOTH.saturating_sub(PRICE_SPLITTER),
        (_, RS_RANGE) => PRICE_RANGE,
        (_, RS_SPLIT) => PRICE_SPLITTER,
        (_, RS_BOTH) => PRICE_BOTH,
        _ => return None,
    })
}

/// Formats a dollar amount with thousands commas (`2500` -> `"$2,500"`).
pub fn format_dollars(amount: u32) -> String {
    let s = format!("{amount}");
    let bytes = s.as_bytes();
    let mut out = String::with_capacity(bytes.len() + 4);
    out.push('$');
    for (i, &b) in bytes.iter().enumerate() {
        let rem = bytes.len() - i;
        if i > 0 && rem % 3 == 0 {
            out.push(',');
        }
        out.push(b as char);
    }
    out
}

/// Average step between neighbouring forward gears (`< 1`, taller each gear), from the first and
/// top forward ratios of a box with `top_gear` forward gears.
pub fn gear_step(r_first: f32, r_top: f32, top_gear: i32) -> f32 {
    if top_gear < 2 || !(r_first.is_finite() && r_top.is_finite()) || r_first <= 0.0 || r_top <= 0.0 {
        return STEP_SINGLE;
    }
    let span = r_top / r_first;
    if !(span > 0.0 && span < 1.0) {
        return STEP_SINGLE;
    }
    libm_powf(span, 1.0 / (top_gear - 1) as f32).clamp(STEP_MIN, STEP_MAX)
}

/// The multiplier on the effective gear ratio for a forward gear: 1.0 in high range with the split
/// low (and whenever the feature is off), [`LOW_RANGE_REDUCTION`] in low range (shorter gearing),
/// times the half step (taller) with the split high.
pub fn ratio_factor(r_first: f32, r_top: f32, top_gear: i32, mode: u8, high: bool, split: bool) -> f32 {
    let low = !high && (mode & RS_RANGE) != 0;
    let split = split && (mode & RS_SPLIT) != 0;
    let mut f = 1.0;
    if low {
        f *= LOW_RANGE_REDUCTION;
    }
    if split {
        f *= sqrt_f32(gear_step(r_first, r_top, top_gear));
    }
    f
}

/// HUD gear text: "L3" / "H5" with the range on, "4+" with the split high, "H4+" with both; R and N
/// (and everything with the feature off) stay as before.
pub fn gear_label_into<'a>(buf: &'a mut [u8; 4], gear: i8, mode: u8, high: bool, split: bool) -> &'a str {
    let mut n = 0;
    let mut push = |c: u8, n: &mut usize| {
        if *n < buf.len() {
            buf[*n] = c;
            *n += 1;
        }
    };
    match gear {
        g if g < 0 => push(b'R', &mut n),
        0 => push(b'N', &mut n),
        g => {
            if (mode & RS_RANGE) != 0 {
                push(if high { b'H' } else { b'L' }, &mut n);
            }
            let g = g.clamp(1, 9) as u8;
            push(b'0' + g, &mut n);
            if (mode & RS_SPLIT) != 0 && split {
                push(b'+', &mut n);
            }
        }
    }
    core::str::from_utf8(&buf[..n]).unwrap_or("N")
}

/// Whether a range change is allowed now: in Neutral, with the clutch in, with the automatic
/// clutch (it dips the clutch for the change like for a gear change), or always with "range shift
/// without clutch".
pub fn range_shift_allowed(no_clutch: bool, gear: i8, clutch_in: bool, manual_clutch: bool) -> bool {
    no_clutch || gear == 0 || clutch_in || !manual_clutch
}

/// One button's edge detection. Returns true once per press: on the press, or for `tap_only` on
/// the release of a press shorter than [`TAP_MAX_MS`].
pub fn step_button(down: bool, prev: &mut bool, since: &mut u64, now: u64, tap_only: bool) -> bool {
    let was = *prev;
    *prev = down;
    if down && !was {
        *since = now;
        return !tap_only;
    }
    if !down && was {
        let held = now.saturating_sub(*since);
        *since = 0;
        return tap_only && held < TAP_MAX_MS;
    }
    false
}

/// What the caller should block in the game this frame for the bound D-pad buttons. D-pad Left
/// is never blocked: blocking anything on it from the physics thread made the vehicle menu (hold
/// D-pad Left) open only some of the time (see the 0.4.0 note in `lib.rs`).
#[derive(Clone, Copy, Default, PartialEq, Eq, Debug)]
pub struct Suppress {
    /// The game's D-pad Right actions (radio, lights).
    pub right: bool,
    /// The game's D-pad Down actions (HUD, radio wheel, lights).
    pub down: bool,
}

/// Polls the range / splitter pad buttons once and queues presses (the keys are VIper actions:
/// [`queue_key_press`]). `buttons` is the raw pad, `game_*` the game's own D-pad actions (native DualSense).
/// Nothing is read or queued while the feature is off, in the automatic selector, or while a menu
/// is open (`blocked`).
#[allow(clippy::too_many_arguments)]
pub fn poll(
    now: u64,
    blocked: bool,
    auto_mode: bool,
    dpad_shift_preset: bool,
    buttons: u16,
    game_left: bool,
    game_right: bool,
    game_down: bool,
) -> Suppress {
    if RS_POLL_LOCK.swap(true, Ordering::Acquire) {
        return Suppress::default();
    }
    let out = poll_locked(now, blocked, auto_mode, dpad_shift_preset, buttons, game_left, game_right, game_down);
    RS_POLL_LOCK.store(false, Ordering::Release);
    out
}

#[allow(clippy::too_many_arguments)]
fn poll_locked(
    now: u64,
    blocked: bool,
    auto_mode: bool,
    dpad_shift_preset: bool,
    buttons: u16,
    game_left: bool,
    game_right: bool,
    game_down: bool,
) -> Suppress {
    let mode = RS_MODE.load(Ordering::Relaxed);
    if blocked {
        // Forget held state so a button held into / out of a menu never fires on release.
        RS_HELD.store(0, Ordering::Relaxed);
        RS_RANGE_PAD_SINCE.store(0, Ordering::Relaxed);
        RS_SPLIT_PAD_SINCE.store(0, Ordering::Relaxed);
        RS_CYCLE_PAD_SINCE.store(0, Ordering::Relaxed);
        return Suppress::default();
    }
    let pad_down = |b: PadButton| -> bool {
        match b {
            PadButton::Off => false,
            PadButton::DpadDown if dpad_shift_preset => false,
            PadButton::DpadLeft => (buttons & b.bit()) != 0 || game_left,
            PadButton::DpadRight => (buttons & b.bit()) != 0 || game_right,
            PadButton::DpadDown => (buttons & b.bit()) != 0 || game_down,
        }
    };

    let range_pad = PadButton::from_u8(RS_RANGE_PAD.load(Ordering::Relaxed));
    let split_pad = PadButton::from_u8(RS_SPLIT_PAD.load(Ordering::Relaxed));
    let cycle_pad = PadButton::from_u8(RS_CYCLE_PAD.load(Ordering::Relaxed));
    // v0.4.19: the mode-cycle button works with the feature off too (Off -> Range), never on the
    // range or splitter button.
    let cycle_pad_down = cycle_pad != range_pad && cycle_pad != split_pad && pad_down(cycle_pad);

    let mut held = RS_HELD.load(Ordering::Relaxed);
    if mode == 0 || auto_mode {
        held &= !(HELD_RANGE_PAD | HELD_SPLIT_PAD);
        RS_RANGE_PAD_SINCE.store(0, Ordering::Relaxed);
        RS_SPLIT_PAD_SINCE.store(0, Ordering::Relaxed);
    }
    let mut edge = |bit: u8, down: bool, since: &AtomicU64, tap_only: bool| -> bool {
        let mut prev = (held & bit) != 0;
        let mut s = since.load(Ordering::Relaxed);
        let fired = step_button(down, &mut prev, &mut s, now, tap_only);
        since.store(s, Ordering::Relaxed);
        if prev {
            held |= bit;
        } else {
            held &= !bit;
        }
        fired
    };

    let cycle_btn = edge(HELD_CYCLE_PAD, cycle_pad_down, &RS_CYCLE_PAD_SINCE, cycle_pad.tap_only());
    if cycle_btn {
        RS_PENDING_CYCLE.fetch_add(1, Ordering::AcqRel);
    }
    let range_on = (mode & RS_RANGE) != 0 && !auto_mode;
    let split_on = (mode & RS_SPLIT) != 0 && !auto_mode;

    let range_pad_down = range_on && pad_down(range_pad);
    let split_pad_down = split_on && split_pad != range_pad && pad_down(split_pad);
    let range_btn = edge(HELD_RANGE_PAD, range_pad_down, &RS_RANGE_PAD_SINCE, range_pad.tap_only());
    let split_btn = edge(HELD_SPLIT_PAD, split_pad_down, &RS_SPLIT_PAD_SINCE, split_pad.tap_only());
    RS_HELD.store(held, Ordering::Relaxed);

    if range_btn {
        RS_PENDING_RANGE.fetch_add(1, Ordering::AcqRel);
    }
    if split_btn {
        RS_PENDING_SPLIT.fetch_add(1, Ordering::AcqRel);
    }

    // Block the game's own action of a bound D-pad button while it is held and just after.
    for (b, down) in [(range_pad, range_pad_down), (split_pad, split_pad_down), (cycle_pad, cycle_pad_down)] {
        if !down {
            continue;
        }
        let until = now.saturating_add(SUPPRESS_TAIL_MS);
        match b {
            PadButton::DpadRight => RS_SUPPRESS_RIGHT_UNTIL.store(until, Ordering::Relaxed),
            PadButton::DpadDown => RS_SUPPRESS_DOWN_UNTIL.store(until, Ordering::Relaxed),
            PadButton::DpadLeft | PadButton::Off => {}
        }
    }
    Suppress {
        right: now < RS_SUPPRESS_RIGHT_UNTIL.load(Ordering::Relaxed),
        down: now < RS_SUPPRESS_DOWN_UNTIL.load(Ordering::Relaxed),
    }
}

/// Back to high range (stock gearing), split low (a new car, the feature switched off).
pub fn reset_box() {
    RS_HIGH.store(true, Ordering::Relaxed);
    RS_SPLIT_HIGH.store(false, Ordering::Relaxed);
    RS_PENDING_RANGE.store(0, Ordering::Relaxed);
    RS_PENDING_SPLIT.store(0, Ordering::Relaxed);
    RS_PENDING_CYCLE.store(0, Ordering::Relaxed);
}

/// v0.4.17: a press of the `range` / `splitter` VIper action (keyboard, rebindable in Key
/// Bindings), queued like a pad press. Nothing is queued while that part is off; the home tick
/// drops presses in the automatic selector.
pub fn queue_key_press(range: bool) {
    let mode = RS_MODE.load(Ordering::Relaxed);
    if range && (mode & RS_RANGE) != 0 {
        RS_PENDING_RANGE.fetch_add(1, Ordering::AcqRel);
    } else if !range && (mode & RS_SPLIT) != 0 {
        RS_PENDING_SPLIT.fetch_add(1, Ordering::AcqRel);
    }
}

/// The range / splitter settings a config file holds (`[mod] mt_range_splitter`, `mt_range_without_clutch`, `mt_range_pad`, `mt_splitter_pad`).
#[derive(Clone, Copy, Default, PartialEq, Eq, Debug)]
pub struct FileCfg {
    pub mode: Option<u8>,
    pub no_clutch: Option<bool>,
    pub range_pad: Option<PadButton>,
    pub split_pad: Option<PadButton>,
    /// v0.4.19 `mt_range_mode_pad`: the mode-cycle button.
    pub cycle_pad: Option<PadButton>,
}

pub fn read_file_cfg(cfg: &Config) -> FileCfg {
    let get = |k: &str| cfg.get(k);
    FileCfg {
        mode: get("mod.mt_range_splitter").and_then(parse_mode),
        no_clutch: cfg.get_bool("mod.mt_range_without_clutch").and_then(|r| r.ok()),
        range_pad: get("mod.mt_range_pad").and_then(PadButton::parse),
        split_pad: get("mod.mt_splitter_pad").and_then(PadButton::parse),
        cycle_pad: get("mod.mt_range_mode_pad").and_then(PadButton::parse),
    }
}

fn sqrt_f32(x: f32) -> f32 {
    if !(x > 0.0) || !x.is_finite() {
        return 0.0;
    }
    // Newton's method (no_std: no `f32::sqrt`).
    let mut y = if x > 1.0 { x } else { 1.0 };
    for _ in 0..24 {
        y = 0.5 * (y + x / y);
    }
    y
}

/// `x^p` for `x > 0` (no_std), via exp(p * ln x).
fn libm_powf(x: f32, p: f32) -> f32 {
    if !(x > 0.0) || !x.is_finite() {
        return 0.0;
    }
    exp_f64(p as f64 * ln_f64(x as f64)) as f32
}

fn ln_f64(x: f64) -> f64 {
    // ln x = 2 * atanh((x - 1) / (x + 1)), after scaling x into [0.5, 2).
    let mut x = x;
    let mut k = 0i32;
    while x > 2.0 {
        x *= 0.5;
        k += 1;
    }
    while x < 0.5 {
        x *= 2.0;
        k -= 1;
    }
    let t = (x - 1.0) / (x + 1.0);
    let t2 = t * t;
    let mut term = t;
    let mut sum = 0.0;
    let mut n = 1.0;
    for _ in 0..40 {
        sum += term / n;
        term *= t2;
        n += 2.0;
    }
    2.0 * sum + k as f64 * core::f64::consts::LN_2
}

fn exp_f64(x: f64) -> f64 {
    // e^x = 2^k * e^r with |r| <= ln2 / 2.
    let k = (x / core::f64::consts::LN_2 + if x >= 0.0 { 0.5 } else { -0.5 }) as i32;
    let r = x - k as f64 * core::f64::consts::LN_2;
    let mut term = 1.0;
    let mut sum = 1.0;
    for i in 1..30 {
        term *= r / i as f64;
        sum += term;
    }
    let mut s = sum;
    if k >= 0 {
        for _ in 0..k {
            s *= 2.0;
        }
    } else {
        for _ in 0..(-k) {
            s *= 0.5;
        }
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A typical six-speed: 1st 3.6 down to 6th 0.8.
    const SIX: [f32; 6] = [3.6, 2.4, 1.7, 1.3, 1.0, 0.8];

    fn eff(r: &[f32], gear: usize, mode: u8, high: bool, split: bool) -> f32 {
        r[gear - 1] * ratio_factor(r[0], r[r.len() - 1], r.len() as i32, mode, high, split)
    }

    #[test]
    fn off_and_high_unsplit_keep_the_cars_own_ratios() {
        for mode in [0, RS_RANGE, RS_SPLIT, RS_BOTH] {
            assert_eq!(ratio_factor(3.6, 0.8, 6, mode, true, false), 1.0);
        }
        // Low / split flags left set while the feature (or that part) is off change nothing.
        assert_eq!(ratio_factor(3.6, 0.8, 6, 0, false, true), 1.0);
        assert_eq!(ratio_factor(3.6, 0.8, 6, RS_SPLIT, false, false), 1.0);
        assert_eq!(ratio_factor(3.6, 0.8, 6, RS_RANGE, true, true), 1.0);
    }

    #[test]
    fn high_is_stock_and_low_is_a_reduction_on_every_gear() {
        let r = SIX;
        for g in 1..=6 {
            // High range = the car's own gear, exactly (0.4.18 bug: high was ~0.17x, barely moved).
            assert_eq!(eff(&r, g, RS_RANGE, true, false), r[g - 1]);
            // Low range = the same gear times the reduction: shorter, more torque, lower top speed.
            let lo = eff(&r, g, RS_RANGE, false, false);
            assert!((lo / r[g - 1] - LOW_RANGE_REDUCTION).abs() < 1e-6, "gear {g}: {lo}");
        }
        assert!((2.0..=2.5).contains(&LOW_RANGE_REDUCTION));
        // Each low gear keeps the stock gear's relative spacing.
        assert!((eff(&r, 4, RS_RANGE, false, false) / eff(&r, 3, RS_RANGE, false, false) - 1.3 / 1.7).abs() < 1e-5);
    }

    #[test]
    fn splitter_sits_half_a_step_between_gears() {
        let r = SIX;
        let step = gear_step(3.6, 0.8, 6);
        for g in 1..=6 {
            let lo = eff(&r, g, RS_SPLIT, false, false);
            let hi = eff(&r, g, RS_SPLIT, false, true);
            assert!(hi < lo);
            assert!((hi / lo - sqrt_f32(step)).abs() < 1e-5);
        }
        // With both, inside either range: 1 1+ 2 2+ ... 6+ is 12 positions, taller every time,
        // and the low range is the high range times the reduction position for position.
        for high in [false, true] {
            let mut seq = alloc::vec::Vec::new();
            for g in 1..=6 {
                for split in [false, true] {
                    seq.push(eff(&r, g, RS_BOTH, high, split));
                }
            }
            assert_eq!(seq.len(), 12);
            for w in seq.windows(2) {
                assert!(w[1] < w[0], "not taller: {:?}", seq);
            }
        }
        for g in 1..=6 {
            for split in [false, true] {
                let ratio = eff(&r, g, RS_BOTH, false, split) / eff(&r, g, RS_BOTH, true, split);
                assert!((ratio - LOW_RANGE_REDUCTION).abs() < 1e-5);
            }
        }
    }

    #[test]
    fn geometric_box_split_is_exactly_halfway() {
        // A perfectly geometric 5-speed (step 0.7): the split high of gear k is sqrt(0.7) taller,
        // the geometric middle between k and k+1.
        let r: [f32; 5] = [3.0, 2.1, 1.47, 1.029, 0.7203];
        let step = gear_step(r[0], r[4], 5);
        assert!((step - 0.7).abs() < 1e-4);
        let mid = eff(&r, 2, RS_SPLIT, false, true);
        let geo_mid = sqrt_f32(r[1] * r[2]);
        assert!((mid - geo_mid).abs() < 1e-3, "{mid} vs {geo_mid}");
    }

    #[test]
    fn odd_boxes_get_a_sane_step() {
        // One forward gear, flat or broken ratios: the fallback step, never NaN or zero.
        for (a, b, n) in [(3.0, 3.0, 1), (3.0, 3.0, 4), (0.0, 1.0, 4), (f32::NAN, 1.0, 4), (1.0, 2.0, 4)] {
            let s = gear_step(a, b, n);
            assert!(s.is_finite() && (STEP_MIN..=STEP_MAX).contains(&s), "{a} {b} {n} -> {s}");
            let f = ratio_factor(a, b, n, RS_BOTH, true, true);
            assert!(f.is_finite() && f > 0.0 && f < 1.0, "{a} {b} {n} -> {f}");
            let f = ratio_factor(a, b, n, RS_BOTH, false, true);
            assert!(f.is_finite() && f > 1.0 && f < LOW_RANGE_REDUCTION, "{a} {b} {n} -> {f}");
        }
        // A wide 2-speed: the step is clamped so the split stays a half step.
        assert_eq!(gear_step(4.0, 0.5, 2), STEP_MIN);
    }

    #[test]
    fn hud_labels() {
        let mut b = [0u8; 4];
        assert_eq!(gear_label_into(&mut b, 3, 0, true, true), "3");
        assert_eq!(gear_label_into(&mut b, 3, RS_RANGE, false, false), "L3");
        assert_eq!(gear_label_into(&mut b, 5, RS_RANGE, true, true), "H5");
        assert_eq!(gear_label_into(&mut b, 4, RS_SPLIT, true, true), "4+");
        assert_eq!(gear_label_into(&mut b, 4, RS_SPLIT, false, false), "4");
        assert_eq!(gear_label_into(&mut b, 4, RS_BOTH, true, true), "H4+");
        assert_eq!(gear_label_into(&mut b, 0, RS_BOTH, true, true), "N");
        assert_eq!(gear_label_into(&mut b, -1, RS_BOTH, true, true), "R");
    }

    #[test]
    fn range_shift_needs_clutch_or_neutral_unless_allowed() {
        // Manual clutch, in gear, clutch out: refused.
        assert!(!range_shift_allowed(false, 3, false, true));
        assert!(range_shift_allowed(false, 3, true, true));
        assert!(range_shift_allowed(false, 0, false, true));
        assert!(range_shift_allowed(true, 3, false, true));
        // Auto clutch dips the clutch itself.
        assert!(range_shift_allowed(false, 3, false, false));
    }

    #[test]
    fn each_press_counts_once_and_d_pad_left_is_a_tap() {
        let (mut prev, mut since) = (false, 0u64);
        // Press fires once, holding does not repeat, release does not fire.
        assert!(step_button(true, &mut prev, &mut since, 100, false));
        assert!(!step_button(true, &mut prev, &mut since, 116, false));
        assert!(!step_button(true, &mut prev, &mut since, 900, false));
        assert!(!step_button(false, &mut prev, &mut since, 916, false));
        // Tap-only: nothing on press, fires on a short release, not after a long hold.
        assert!(!step_button(true, &mut prev, &mut since, 1000, true));
        assert!(step_button(false, &mut prev, &mut since, 1200, true));
        assert!(!step_button(true, &mut prev, &mut since, 2000, true));
        assert!(!step_button(false, &mut prev, &mut since, 2000 + TAP_MAX_MS + 1, true));
    }

    #[test]
    fn pad_choices_skip_clashes() {
        use PadButton::*;
        assert_eq!(Off.next(DpadRight, false), DpadLeft);
        assert_eq!(DpadLeft.next(DpadRight, false), DpadDown);
        assert_eq!(DpadLeft.next(DpadRight, true), Off);
        assert_eq!(DpadDown.next(DpadLeft, false), Off);
        assert_eq!(Off.next(Off, false), DpadLeft);
        assert_eq!(PadButton::parse("D-Pad Down"), Some(DpadDown));
        assert_eq!(PadButton::parse("left"), Some(DpadLeft));
        assert_eq!(PadButton::parse("bogus"), None);
    }

    #[test]
    fn cycle_button_skips_range_and_splitter_buttons() {
        use PadButton::*;
        // Defaults (range Left, splitter Right): Off -> Down -> Off.
        assert_eq!(Off.next_avoiding(DpadLeft, DpadRight, false), DpadDown);
        assert_eq!(DpadDown.next_avoiding(DpadLeft, DpadRight, false), Off);
        // D-pad Up / Down shift preset: Down is taken too, so only Off.
        assert_eq!(Off.next_avoiding(DpadLeft, DpadRight, true), Off);
        // Splitter button off: Right is free.
        assert_eq!(Off.next_avoiding(DpadLeft, Off, true), DpadRight);
    }

    #[test]
    fn cycle_pad_queues_a_press_with_the_feature_off() {
        const DOWN: u16 = XINPUT_DPAD_DOWN;
        RS_MODE.store(0, Ordering::Relaxed);
        RS_CYCLE_PAD.store(PadButton::DpadDown as u8, Ordering::Relaxed);
        RS_PENDING_CYCLE.store(0, Ordering::Relaxed);
        RS_PENDING_RANGE.store(0, Ordering::Relaxed);
        RS_HELD.store(0, Ordering::Relaxed);
        let sup = poll(10_000, false, false, false, DOWN, false, false, false);
        assert!(sup.down, "the game's D-pad Down is blocked while the cycle button is held");
        poll(10_050, false, false, false, DOWN, false, false, false);
        poll(10_100, false, false, false, 0, false, false, false);
        assert_eq!(RS_PENDING_CYCLE.load(Ordering::Relaxed), 1);
        // Inside a menu nothing is queued.
        poll(20_000, true, false, false, DOWN, false, false, false);
        assert_eq!(RS_PENDING_CYCLE.load(Ordering::Relaxed), 1);
        // With the D-pad Up / Down shift preset, D-pad Down never cycles.
        RS_HELD.store(0, Ordering::Relaxed);
        poll(30_000, false, false, true, DOWN, false, false, false);
        assert_eq!(RS_PENDING_CYCLE.load(Ordering::Relaxed), 1);
        RS_CYCLE_PAD.store(0, Ordering::Relaxed);
        RS_PENDING_CYCLE.store(0, Ordering::Relaxed);
        RS_HELD.store(0, Ordering::Relaxed);
    }

    #[test]
    fn modes_cycle_and_parse() {
        assert_eq!(next_mode(0), RS_RANGE);
        assert_eq!(next_mode(RS_RANGE), RS_SPLIT);
        assert_eq!(next_mode(RS_SPLIT), RS_BOTH);
        assert_eq!(next_mode(RS_BOTH), 0);
        assert_eq!(next_policy(RS_AUTO), 0);
        assert_eq!(next_policy(0), RS_RANGE);
        assert_eq!(next_policy(RS_RANGE), RS_SPLIT);
        assert_eq!(next_policy(RS_SPLIT), RS_BOTH);
        assert_eq!(next_policy(RS_BOTH), RS_AUTO);
        assert_eq!(parse_mode("\"range+splitter\""), Some(RS_BOTH));
        assert_eq!(parse_mode("splitter"), Some(RS_SPLIT));
        assert_eq!(parse_mode("off"), Some(0));
        assert_eq!(parse_mode("auto"), Some(RS_AUTO));
        assert_eq!(parse_mode("per_car"), Some(RS_AUTO));
        assert_eq!(parse_mode("x"), None);
    }

    #[test]
    fn default_fit_matches_offroad_trucks_and_phantom() {
        // Phantom gets Range + Splitter.
        assert_eq!(default_fit(MODEL_PHANTOM, 0xC37A_7332), RS_BOTH);
        // Packer, Hauler, Biff, Rubble, Guardian TX2 get Splitter.
        for &m in SPLITTER_TRUCK_MODELS {
            assert_eq!(default_fit(m, 0xC37A_7332), RS_SPLIT, "truck {m:#x}");
        }
        // Off-Road Vehicles and Pickups get Range.
        assert_eq!(default_fit(0x5414_B212_485D_F7C9, VEH_TYPE_PICKUP), RS_RANGE); // Sandking XL
        assert_eq!(default_fit(0x1111_2222_3333_4444, VEH_TYPE_OFFROAD), RS_RANGE);
        // Dedicated 4x4s (Kamacho, Mesa, Crawler, Hellion, Dubsta, '70 Riata, Patriot) get Range.
        for &m in OFFROAD_4X4_MODELS {
            assert_eq!(default_fit(m, 0x1DC2_FBAD), RS_RANGE, "4x4 {m:#x}");
        }
        // Normal cars (e.g. Banshee) default to Stock / Off.
        assert_eq!(default_fit(0xDEAD_BEEF_CAFE_BABE, 0x1DC2_FBAD), 0);
    }

    #[test]
    fn per_car_persistence_key_and_shop_pricing() {
        assert_eq!(normalize_plate(b"48KLM921"), Some(String::from("48KLM921")));
        assert_eq!(normalize_plate(b" 12ab 34\0"), Some(String::from("12AB34")));
        assert_eq!(normalize_plate(b"\0\0\0\0\0\0\0\0"), None);
        assert_eq!(normalize_plate(b"        "), None);
        assert_eq!(normalize_plate(b"\xff\xfeAB12"), None);
        assert_eq!(
            car_store_key(0xD9DF_B2A3_3DCC_6CD0, Some("48KLM921")),
            "d9dfb2a33dcc6cd0:48KLM921"
        );
        assert_eq!(car_store_key(0xD9DF_B2A3_3DCC_6CD0, None), "d9dfb2a33dcc6cd0");

        // Policy resolution: Auto uses installed upgrade if any, else default fit.
        assert_eq!(resolve_effective_mode(RS_AUTO, RS_RANGE, None), RS_RANGE);
        assert_eq!(resolve_effective_mode(RS_AUTO, 0, Some(RS_SPLIT)), RS_SPLIT);
        assert_eq!(resolve_effective_mode(RS_AUTO, RS_SPLIT, Some(RS_BOTH)), RS_BOTH);
        // Explicit global override wins over both.
        assert_eq!(resolve_effective_mode(0, RS_BOTH, Some(RS_BOTH)), 0);
        assert_eq!(resolve_effective_mode(RS_BOTH, 0, None), RS_BOTH);

        // Shop upgrade costs: no double-buy, partial upgrade discount to Both.
        assert_eq!(upgrade_cost(0, RS_RANGE), Some(PRICE_RANGE));
        assert_eq!(upgrade_cost(0, RS_SPLIT), Some(PRICE_SPLITTER));
        assert_eq!(upgrade_cost(0, RS_BOTH), Some(PRICE_BOTH));
        assert_eq!(upgrade_cost(RS_RANGE, RS_RANGE), None);
        assert_eq!(upgrade_cost(RS_RANGE, RS_BOTH), Some(PRICE_BOTH - PRICE_RANGE));
        assert_eq!(upgrade_cost(RS_SPLIT, RS_BOTH), Some(PRICE_BOTH - PRICE_SPLITTER));
        assert_eq!(upgrade_cost(RS_BOTH, RS_BOTH), None);
        assert_eq!(format_dollars(2500), "$2,500");
        assert_eq!(format_dollars(5000), "$5,000");
        assert_eq!(format_dollars(0), "$0");
    }

    #[test]
    fn default_jake_fit_matches_splitter_trucks_and_phantom() {
        // Phantom and all five heavy splitter trucks get a Jake brake by default.
        assert!(default_jake_fit(MODEL_PHANTOM));
        for &m in SPLITTER_TRUCK_MODELS {
            assert!(default_jake_fit(m), "splitter truck {m:#x} should default to jake brake");
            assert_eq!(default_fit(m, 0xC37A_7332) & RS_SPLIT, RS_SPLIT);
        }
        // Off-roaders / pickups / regular road cars do NOT get a Jake brake by default.
        assert!(!default_jake_fit(0x5414_B212_485D_F7C9)); // Sandking XL
        assert!(!default_jake_fit(0x4892_BE1F_9E76_DE37)); // Banshee
        assert!(!default_jake_fit(0xF061_C096_18DF_81F2)); // Comet S2
        for &m in OFFROAD_4X4_MODELS {
            assert!(!default_jake_fit(m), "off-roader {m:#x} should not default to jake brake");
        }
    }

    #[test]
    fn jake_policy_and_shop_pricing() {
        // Policy cycling and parsing.
        assert_eq!(next_jake_policy(JAKE_POLICY_AUTO), JAKE_POLICY_OFF);
        assert_eq!(next_jake_policy(JAKE_POLICY_OFF), JAKE_POLICY_ALWAYS);
        assert_eq!(next_jake_policy(JAKE_POLICY_ALWAYS), JAKE_POLICY_AUTO);
        assert_eq!(parse_jake_policy("auto"), Some(JAKE_POLICY_AUTO));
        assert_eq!(parse_jake_policy("per_car"), Some(JAKE_POLICY_AUTO));
        assert_eq!(parse_jake_policy("off"), Some(JAKE_POLICY_OFF));
        assert_eq!(parse_jake_policy("always"), Some(JAKE_POLICY_ALWAYS));
        assert_eq!(parse_jake_policy("always_on"), Some(JAKE_POLICY_ALWAYS));
        assert_eq!(parse_jake_policy("bogus"), None);

        // Policy resolution: Auto respects factory default & per-car purchase.
        assert!(resolve_effective_jake(JAKE_POLICY_AUTO, true, None));
        assert!(!resolve_effective_jake(JAKE_POLICY_AUTO, false, None));
        assert!(resolve_effective_jake(JAKE_POLICY_AUTO, false, Some(true)));
        assert!(!resolve_effective_jake(JAKE_POLICY_OFF, true, Some(true)));
        assert!(resolve_effective_jake(JAKE_POLICY_ALWAYS, false, None));

        // Shop cost & persistence key format.
        assert_eq!(jake_upgrade_cost(false), Some(PRICE_JAKE_BRAKE));
        assert_eq!(jake_upgrade_cost(true), None);
        assert_eq!(format_dollars(PRICE_JAKE_BRAKE), "$2,000");
        assert_eq!(
            format!("{}{}", JAKE_CAR_STORE_PREFIX, car_store_key(0x4892_BE1F_9E76_DE37, Some("CR511X"))),
            "mt.jake_car.4892be1f9e76de37:CR511X"
        );
    }

    #[test]
    fn file_config_reads_settings() {
        let (cfg, _) = Config::parse(
            "[keys]\nrange = \"Home, Insert\"\nsplitter = \"Shift+Delete\"\n[mod]\nmt_range_splitter = both\nmt_range_without_clutch = true\nmt_range_pad = \"D-Pad Down\"\nmt_splitter_pad = off\nmt_range_mode_pad = down\n",
        );
        let f = read_file_cfg(&cfg);
        assert_eq!(f.mode, Some(RS_BOTH));
        assert_eq!(f.no_clutch, Some(true));
        assert_eq!(f.range_pad, Some(PadButton::DpadDown));
        assert_eq!(f.split_pad, Some(PadButton::Off));
        assert_eq!(f.cycle_pad, Some(PadButton::DpadDown));
        let (empty, _) = Config::parse("");
        assert_eq!(read_file_cfg(&empty), FileCfg::default());
    }

    #[test]
    fn math_helpers() {
        assert!((sqrt_f32(2.0) - 1.414_213_5).abs() < 1e-5);
        assert!((libm_powf(0.25, 0.5) - 0.5).abs() < 1e-5);
        assert!((libm_powf(0.2, 0.2) - 0.724_779_7).abs() < 1e-4);
    }
}
