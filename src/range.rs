//! v0.4.15: truck-style range box and splitter.
//!
//! Both sit on top of the game's own gear ratios, as one multiplier on the effective ratio the
//! gearbox hook writes (`ratios[gear] * final_drive`):
//!
//! * Range box: low range is the car's own gears 1..N. High range continues past them: gear k in
//!   high range is gear k times the box's whole spread plus one average gear step, so H1 sits one
//!   step above the top low gear and the box has 2N gears.
//! * Splitter: the high half of a gear is half a gear step taller (the square root of the average
//!   step), so it sits between gear k and k+1.
//!
//! Reverse, Neutral and the automatic selector never use either. Everything here is pure or works
//! on the atomics below, so it can run on the physics thread and the home thread alike.

use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicU8, Ordering};

use viper_rt::config::Config;
use viper_rt::keys;

/// `mt_range_splitter` bits (also the menu's cycle order: Off, Range, Splitter, Both).
pub const RS_RANGE: u8 = 1;
pub const RS_SPLIT: u8 = 2;
pub const RS_BOTH: u8 = RS_RANGE | RS_SPLIT;

/// Which parts are on (`RS_*` bits; 0 = the feature is off and nothing below changes anything).
pub static RS_MODE: AtomicU8 = AtomicU8::new(0);
/// High range selected.
pub static RS_HIGH: AtomicBool = AtomicBool::new(false);
/// Splitter in its high (taller) half.
pub static RS_SPLIT_HIGH: AtomicBool = AtomicBool::new(false);
/// Range changes allowed without the clutch (and in gear).
pub static RS_NO_CLUTCH: AtomicBool = AtomicBool::new(false);
/// Pad buttons ([`PadButton`] as u8).
pub static RS_RANGE_PAD: AtomicU8 = AtomicU8::new(PadButton::DpadLeft as u8);
pub static RS_SPLIT_PAD: AtomicU8 = AtomicU8::new(PadButton::DpadRight as u8);
/// Keyboard keys: up to two virtual-key codes each, packed low byte first (0 = none).
pub static RS_RANGE_KEYS: AtomicU32 = AtomicU32::new(DEFAULT_RANGE_VK as u32);
pub static RS_SPLIT_KEYS: AtomicU32 = AtomicU32::new(DEFAULT_SPLIT_VK as u32);
/// Presses not yet handled by the home thread (each press counts once).
pub static RS_PENDING_RANGE: AtomicU32 = AtomicU32::new(0);
pub static RS_PENDING_SPLIT: AtomicU32 = AtomicU32::new(0);

// Edge-detection state, shared by whichever thread polls (only one does at a time: the physics
// hook while it runs, the home tick otherwise; the poll takes `RS_POLL_LOCK`).
static RS_POLL_LOCK: AtomicBool = AtomicBool::new(false);
static RS_HELD: AtomicU8 = AtomicU8::new(0);
static RS_RANGE_PAD_SINCE: AtomicU64 = AtomicU64::new(0);
static RS_SPLIT_PAD_SINCE: AtomicU64 = AtomicU64::new(0);
static RS_SUPPRESS_RIGHT_UNTIL: AtomicU64 = AtomicU64::new(0);
static RS_SUPPRESS_DOWN_UNTIL: AtomicU64 = AtomicU64::new(0);

const HELD_RANGE_KEY: u8 = 1;
const HELD_SPLIT_KEY: u8 = 2;
const HELD_RANGE_PAD: u8 = 4;
const HELD_SPLIT_PAD: u8 = 8;

/// Keyboard defaults: L (range) and K (splitter). Plain keys no other store mod, VIper, the game's
/// driving keys or Keyboard and Mouse Settings use (Home / Delete / Insert are taken by VR,
/// Noclip and Epoch).
pub const DEFAULT_KEY_RANGE: &str = "L";
pub const DEFAULT_KEY_SPLITTER: &str = "K";
const DEFAULT_RANGE_VK: u8 = 0x4C;
const DEFAULT_SPLIT_VK: u8 = 0x4B;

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

/// Menu / config label of a `RS_*` mode.
pub fn mode_label(mode: u8) -> &'static str {
    match mode & RS_BOTH {
        RS_RANGE => "Range (High / Low)",
        RS_SPLIT => "Splitter",
        RS_BOTH => "Range + Splitter",
        _ => "Off",
    }
}

/// The menu's next mode: Off -> Range -> Splitter -> Range + Splitter -> Off.
pub fn next_mode(mode: u8) -> u8 {
    ((mode & RS_BOTH) + 1) % 4
}

/// `mt_range_splitter` from a config file.
pub fn parse_mode(s: &str) -> Option<u8> {
    let s = s.trim().trim_matches('"').to_ascii_lowercase().replace(['-', '_', ' ', '+'], "");
    Some(match s.as_str() {
        "off" | "false" | "0" | "none" => 0,
        "range" | "1" => RS_RANGE,
        "splitter" | "split" | "2" => RS_SPLIT,
        "both" | "rangesplitter" | "on" | "true" | "3" => RS_BOTH,
        _ => return None,
    })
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

/// The multiplier on the effective gear ratio for a forward gear: 1.0 in low range with the split
/// low (and whenever the feature is off), smaller (taller gearing) in high range and / or with the
/// split high.
pub fn ratio_factor(r_first: f32, r_top: f32, top_gear: i32, mode: u8, high: bool, split: bool) -> f32 {
    let high = high && (mode & RS_RANGE) != 0;
    let split = split && (mode & RS_SPLIT) != 0;
    if !high && !split {
        return 1.0;
    }
    let step = gear_step(r_first, r_top, top_gear);
    let mut f = 1.0;
    if high {
        // Gear k in high range = gear k * (whole spread of the low range) * one more step, so H1
        // continues one step above the top low gear.
        let spread = if top_gear >= 2 && r_first > 0.0 && r_top > 0.0 && r_top < r_first {
            r_top / r_first
        } else {
            1.0
        };
        f *= (spread * step).clamp(0.05, 0.95);
    }
    if split {
        f *= sqrt_f32(step);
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

/// Polls the range / splitter keys and pad buttons once and queues presses. `vk_down` reads the
/// keyboard, `buttons` is the raw pad, `game_*` the game's own D-pad actions (native DualSense).
/// Nothing is read or queued while the feature is off, in the automatic selector, or while a menu
/// is open (`blocked`).
#[allow(clippy::too_many_arguments)]
pub fn poll(
    now: u64,
    blocked: bool,
    auto_mode: bool,
    dpad_shift_preset: bool,
    vk_down: impl Fn(u8) -> bool,
    buttons: u16,
    game_left: bool,
    game_right: bool,
    game_down: bool,
) -> Suppress {
    if RS_POLL_LOCK.swap(true, Ordering::Acquire) {
        return Suppress::default();
    }
    let out = poll_locked(now, blocked, auto_mode, dpad_shift_preset, vk_down, buttons, game_left, game_right, game_down);
    RS_POLL_LOCK.store(false, Ordering::Release);
    out
}

#[allow(clippy::too_many_arguments)]
fn poll_locked(
    now: u64,
    blocked: bool,
    auto_mode: bool,
    dpad_shift_preset: bool,
    vk_down: impl Fn(u8) -> bool,
    buttons: u16,
    game_left: bool,
    game_right: bool,
    game_down: bool,
) -> Suppress {
    let mode = RS_MODE.load(Ordering::Relaxed);
    if mode == 0 || auto_mode || blocked {
        // Forget held state so a button held into / out of a menu never fires on release.
        RS_HELD.store(0, Ordering::Relaxed);
        RS_RANGE_PAD_SINCE.store(0, Ordering::Relaxed);
        RS_SPLIT_PAD_SINCE.store(0, Ordering::Relaxed);
        return Suppress::default();
    }
    let keys_down = |packed: u32| -> bool {
        let a = (packed & 0xFF) as u8;
        let b = ((packed >> 8) & 0xFF) as u8;
        (a != 0 && vk_down(a)) || (b != 0 && vk_down(b))
    };
    let pad_down = |b: PadButton| -> bool {
        match b {
            PadButton::Off => false,
            PadButton::DpadDown if dpad_shift_preset => false,
            PadButton::DpadLeft => (buttons & b.bit()) != 0 || game_left,
            PadButton::DpadRight => (buttons & b.bit()) != 0 || game_right,
            PadButton::DpadDown => (buttons & b.bit()) != 0 || game_down,
        }
    };

    let mut held = RS_HELD.load(Ordering::Relaxed);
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
    // Keys fire on the press, so their press time is never read.
    let key_since = AtomicU64::new(0);

    let range_pad = PadButton::from_u8(RS_RANGE_PAD.load(Ordering::Relaxed));
    let split_pad = PadButton::from_u8(RS_SPLIT_PAD.load(Ordering::Relaxed));
    let range_on = (mode & RS_RANGE) != 0;
    let split_on = (mode & RS_SPLIT) != 0;

    let range_key = edge(HELD_RANGE_KEY, range_on && keys_down(RS_RANGE_KEYS.load(Ordering::Relaxed)), &key_since, false);
    let split_key = edge(HELD_SPLIT_KEY, split_on && keys_down(RS_SPLIT_KEYS.load(Ordering::Relaxed)), &key_since, false);
    let range_pad_down = range_on && pad_down(range_pad);
    let split_pad_down = split_on && split_pad != range_pad && pad_down(split_pad);
    let range_btn = edge(HELD_RANGE_PAD, range_pad_down, &RS_RANGE_PAD_SINCE, range_pad.tap_only());
    let split_btn = edge(HELD_SPLIT_PAD, split_pad_down, &RS_SPLIT_PAD_SINCE, split_pad.tap_only());
    RS_HELD.store(held, Ordering::Relaxed);

    if range_key || range_btn {
        RS_PENDING_RANGE.fetch_add(1, Ordering::AcqRel);
    }
    if split_key || split_btn {
        RS_PENDING_SPLIT.fetch_add(1, Ordering::AcqRel);
    }

    // Block the game's own action of a bound D-pad button while it is held and just after.
    for (b, down) in [(range_pad, range_pad_down), (split_pad, split_pad_down)] {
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

/// Back to low range, split low (a new car, the feature switched off).
pub fn reset_box() {
    RS_HIGH.store(false, Ordering::Relaxed);
    RS_SPLIT_HIGH.store(false, Ordering::Relaxed);
    RS_PENDING_RANGE.store(0, Ordering::Relaxed);
    RS_PENDING_SPLIT.store(0, Ordering::Relaxed);
}

/// Up to two keys of a `[keys]` binding, packed for [`RS_RANGE_KEYS`] (modifiers are ignored, so
/// the key also works with Shift held as the clutch). `None`: missing or unparsable.
pub fn pack_keys(binding: &str) -> Option<u32> {
    let chords = keys::parse_bindings(binding).ok()?;
    let mut packed = 0u32;
    let mut n = 0;
    for c in chords {
        let vk = c.key.vk();
        if vk == 0 || n >= 2 {
            continue;
        }
        packed |= (vk as u32) << (8 * n);
        n += 1;
    }
    Some(packed)
}

/// The range / splitter settings a config file holds (`[keys] range`, `[keys] splitter`,
/// `[mod] mt_range_splitter`, `mt_range_without_clutch`, `mt_range_pad`, `mt_splitter_pad`).
#[derive(Clone, Copy, Default, PartialEq, Eq, Debug)]
pub struct FileCfg {
    pub range_keys: Option<u32>,
    pub split_keys: Option<u32>,
    pub mode: Option<u8>,
    pub no_clutch: Option<bool>,
    pub range_pad: Option<PadButton>,
    pub split_pad: Option<PadButton>,
}

pub fn read_file_cfg(cfg: &Config) -> FileCfg {
    let get = |k: &str| cfg.get(k);
    FileCfg {
        range_keys: get("keys.range").and_then(pack_keys),
        split_keys: get("keys.splitter").and_then(pack_keys),
        mode: get("mod.mt_range_splitter").and_then(parse_mode),
        no_clutch: cfg.get_bool("mod.mt_range_without_clutch").and_then(|r| r.ok()),
        range_pad: get("mod.mt_range_pad").and_then(PadButton::parse),
        split_pad: get("mod.mt_splitter_pad").and_then(PadButton::parse),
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
    fn off_and_low_unsplit_keep_the_cars_own_ratios() {
        for mode in [0, RS_RANGE, RS_SPLIT, RS_BOTH] {
            assert_eq!(ratio_factor(3.6, 0.8, 6, mode, false, false), 1.0);
        }
        // High / split flags left set while the feature (or that part) is off change nothing.
        assert_eq!(ratio_factor(3.6, 0.8, 6, 0, true, true), 1.0);
        assert_eq!(ratio_factor(3.6, 0.8, 6, RS_SPLIT, true, false), 1.0);
        assert_eq!(ratio_factor(3.6, 0.8, 6, RS_RANGE, false, true), 1.0);
    }

    #[test]
    fn range_doubles_the_gears_and_high_continues_past_low() {
        let r = SIX;
        // Low range 1..6 then high range 1..6: 12 strictly taller gears in a row.
        let mut seq = alloc::vec::Vec::new();
        for high in [false, true] {
            for g in 1..=6 {
                seq.push(eff(&r, g, RS_RANGE, high, false));
            }
        }
        assert_eq!(seq.len(), 12);
        for w in seq.windows(2) {
            assert!(w[1] < w[0], "not taller: {:?}", seq);
        }
        // H1 is one average step above L6.
        let step = gear_step(3.6, 0.8, 6);
        let h1 = eff(&r, 1, RS_RANGE, true, false);
        assert!((h1 / 0.8 - step).abs() < 1e-3, "h1={h1} step={step}");
        // Each high gear keeps the low gear's relative spacing.
        assert!((eff(&r, 4, RS_RANGE, true, false) / eff(&r, 3, RS_RANGE, true, false) - 1.3 / 1.7).abs() < 1e-5);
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
        // With both: L1 L1+ L2 ... L6+ H1 H1+ ... H6+ is 24 positions, taller every time.
        let mut seq = alloc::vec::Vec::new();
        for high in [false, true] {
            for g in 1..=6 {
                for split in [false, true] {
                    seq.push(eff(&r, g, RS_BOTH, high, split));
                }
            }
        }
        assert_eq!(seq.len(), 24);
        for w in seq.windows(2) {
            assert!(w[1] < w[0], "not taller: {:?}", seq);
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
    fn modes_cycle_and_parse() {
        assert_eq!(next_mode(0), RS_RANGE);
        assert_eq!(next_mode(RS_RANGE), RS_SPLIT);
        assert_eq!(next_mode(RS_SPLIT), RS_BOTH);
        assert_eq!(next_mode(RS_BOTH), 0);
        assert_eq!(parse_mode("\"range+splitter\""), Some(RS_BOTH));
        assert_eq!(parse_mode("splitter"), Some(RS_SPLIT));
        assert_eq!(parse_mode("off"), Some(0));
        assert_eq!(parse_mode("x"), None);
    }

    #[test]
    fn file_config_reads_keys_and_settings() {
        let (cfg, _) = Config::parse(
            "[keys]\nrange = \"Home, Insert\"\nsplitter = \"Shift+Delete\"\n[mod]\nmt_range_splitter = both\nmt_range_without_clutch = true\nmt_range_pad = \"D-Pad Down\"\nmt_splitter_pad = off\n",
        );
        let f = read_file_cfg(&cfg);
        assert_eq!(f.range_keys, Some(0x24 | (0x2D << 8)));
        assert_eq!(f.split_keys, Some(0x2E));
        assert_eq!(f.mode, Some(RS_BOTH));
        assert_eq!(f.no_clutch, Some(true));
        assert_eq!(f.range_pad, Some(PadButton::DpadDown));
        assert_eq!(f.split_pad, Some(PadButton::Off));
        let (empty, _) = Config::parse("");
        assert_eq!(read_file_cfg(&empty), FileCfg::default());
        assert_eq!(pack_keys("none"), Some(0));
        assert_eq!(pack_keys(DEFAULT_KEY_RANGE), Some(DEFAULT_RANGE_VK as u32));
        assert_eq!(pack_keys(DEFAULT_KEY_SPLITTER), Some(DEFAULT_SPLIT_VK as u32));
    }

    #[test]
    fn math_helpers() {
        assert!((sqrt_f32(2.0) - 1.414_213_5).abs() < 1e-5);
        assert!((libm_powf(0.25, 0.5) - 0.5).abs() < 1e-5);
        assert!((libm_powf(0.2, 0.2) - 0.724_779_7).abs() < 1e-4);
    }
}
