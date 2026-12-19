//! Manual Transmission (`viper_manual_transmission` v0.4.8) for GTA VI (VIper).
//!
//! Hooks directly into GTA VI 1.0.2.1's real drivetrain physics (`CTransmission` + `CEngine`):
//! - Verified call-site hook on `CTransmission::Update` (`0x0519_8B80` -> `0x0519_98F0`) running
//!   synchronously inside GTA VI's physics loop for the player's active vehicle only
//! - True manual gear lock (`R`, `N`, `1`..`top_gear`, auto-read from the car's real `num_gears`):
//!   locks `min_gear_clamp`, `max_gear_clamp`, `current_gear`, `target_gear`, and
//!   `effective_gear_ratio` directly in `CTransmission` so shift points, torque, engine audio,
//!   and downshift RPM blips are 100% genuine
//! - True Neutral (`N`) & Manual Clutch disengagement (`clutch = 0.0`, `clutch_target = 0.0`,
//!   `clutch_slipping = 1` every physics sub-step): zero wheel torque while the real `CEngine`
//!   revs freely with real RPM and exhaust audio
//! - True Reverse (`R`): locks `CTransmission` to `reverse_gear_index` (`ratios[rev] < 0`) and
//!   routes throttle to reverse / brake to brake so the car never creeps or drives forward
//! - Live RPM, idle RPM, and redline read directly from `CEngine` (`VehicleEngineComponent + 0xF0`)
//! - `Auto Clutch` (default) & `Manual Clutch` (with optional engine stall + quick restart)
//! - Rebindable `shift_up` (`PageUp`), `shift_down` (`PageDown`), `clutch`, and `neutral` actions
//! - Optional controller shift & clutch presets (`Circle/B · Square/X`, `LB / RB`, `D-Pad Up / Down`,
//!   plus hold-to-clutch on `LB/L1` or `RB/R1`) and in-game keyboard presets
//! - Crisp bottom-right Scaleform Gear & RPM HUD overlay (`tachometer.gfx`)
//! - Clean restore of gear clamps on vehicle exit/disable and call-site unpatch on hot-reload unload

#![no_std]

extern crate alloc;

use alloc::collections::BTreeMap;
use alloc::format;
use alloc::rc::Rc;
use alloc::string::String;
#[cfg(test)]
use alloc::vec;
use alloc::vec::Vec;
use core::cell::{RefCell, UnsafeCell};
use core::ffi::c_void;
use core::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, AtomicU64, AtomicU8, AtomicUsize, Ordering};

use viper::controls::{self, Control};
use viper::menu::{Event, Menu, MenuHandler, Page, Row};
use viper::pad;
use viper::{Chord, DeathState, Flow, Game, Key, Mod, Result, TaskId, Vec3, Vehicle};
use viper_rt::bus;
use viper_rt::command::{self as raw_cmd, Args as CmdArgs};
use viper_rt::config::Config;
use viper_rt::engine;
use viper_rt::hooks::{self, CallSite, HookStatus};
use viper_rt::keys::{self, read_game_keyboard, KeyState};
use viper_rt::layout::{game as g_layout, Command};
use viper_rt::link::{self, game_addr};
use viper_rt::sys;
use viper_rt::ui::{self, Arg as MovieArg};

mod probe;
mod range;
mod traffic;

viper::register!(register);

const MOD_VERSION: &str = env!("CARGO_PKG_VERSION");

static TACH_GFX: &[u8] = include_bytes!("../movie/tachometer.gfx");

// ---------------------------------------------------------------------------
// Verified GTA VI 1.0.2.1 vehicle drivetrain RVAs, signatures & struct offsets
// ---------------------------------------------------------------------------

// VehicleControlComponent (ECS comp 12): overrides throttle/brake channels.
const GET_CTRL_RVA: u32 = 0x04EC_2D10;
const GET_CTRL_SIG: &[u8] = &[
    0x89, 0xC8, 0x25, 0x00, 0x00, 0x3E, 0x00, 0x3D,
    0x00, 0x00, 0x04, 0x00, 0x75, 0x3A, 0x81, 0xE1,
];
const SET_CHAN_RVA: u32 = 0x0529_9A50;
const SET_CHAN_SIG: &[u8] = &[
    0x48, 0x83, 0xEC, 0x38, 0x8B, 0x44, 0x24, 0x60,
    0x4D, 0x8B, 0x10, 0x4C, 0x8D, 0x44, 0x24, 0x30,
];
const KEY_THROTTLE: u64 = 0xEA01_51DC_0000_0000;
const KEY_BRAKE: u64 = 0x0E83_633C_0000_0000;

// GetVehicleLandingGearComponent: present on airplanes with landing gear.
const GET_LG_RVA: u32 = 0x0057_5280;
const GET_LG_SIG: &[u8] = &[
    0x89, 0xC8, 0x25, 0x00, 0x00, 0x3E, 0x00, 0x3D,
    0x00, 0x00, 0x04, 0x00, 0x75, 0x23, 0x81, 0xE1,
];

// VehicleTransmissionComponent (ECS comp 16): embeds `CTransmission` at `+0x10`.
const GET_TRANS_COMP_RVA: u32 = 0x0505_6860;
const GET_TRANS_COMP_SIG: &[u8] = &[
    0x89, 0xC8, 0x25, 0x00, 0x00, 0x3E, 0x00, 0x3D,
    0x00, 0x00, 0x04, 0x00, 0x75, 0x3A, 0x81, 0xE1,
];
const TRANS_EMBED_OFF: usize = 0x10;

// `CTransmission` field offsets (relative to `trans = trans_comp + 0x10`),
// verified against `CTransmission::UpdateGeared` (0x5199c60) & `SetGearClamp` (0x24e58a0).
const TRANS_RATIOS_PTR_OFF: usize = 0x28;      // *const f32 (gear ratios; rev < 0, fwd > 0)
const TRANS_CLUTCH_OFF: usize = 0x58;          // f32 (0.0 = disengaged, 1.0 = engaged)
const TRANS_CLUTCH_TARGET_OFF: usize = 0x60;   // f32 (0.0..1.0)
const TRANS_CLUTCH_SLIPPING_OFF: usize = 0x6C; // u8  (1 = slipping/open path in 0x51999d0)
const TRANS_SHIFT_TIMER_OFF: usize = 0x70;     // f32
const TRANS_FINAL_DRIVE_OFF: usize = 0x78;     // f32
const TRANS_EFF_RATIO_OFF: usize = 0x84;       // f32 (`ratios[current_gear] * final_drive`)
const TRANS_CURRENT_GEAR_OFF: usize = 0xC4;    // i32 (0 = R, 1..=top_gear = forward)
const TRANS_TARGET_GEAR_OFF: usize = 0xCC;     // i32
const TRANS_NUM_GEARS_OFF: usize = 0xD4;       // i32 (total entries incl. R; top_gear = num - 1)
const TRANS_MAX_GEAR_CLAMP_OFF: usize = 0xD8;  // i32
const TRANS_MIN_GEAR_CLAMP_OFF: usize = 0xDC;  // i32
const TRANS_REV_GEAR_IDX_OFF: usize = 0xE4;    // i32 (usually 0; -1 if no reverse)
const TRANS_FIRST_FWD_IDX_OFF: usize = 0xE8;   // i32 (usually 1)
const TRANS_IS_CVT_OFF: usize = 0xF5;          // u8  (1 = CVT/electric, 0 = geared)

// `CTransmission::SetGearClamp(trans, max_gear, min_gear)`: clamps current & target gear.
const SET_GEAR_CLAMP_RVA: u32 = 0x024E_58A0;
const SET_GEAR_CLAMP_SIG: &[u8] = &[
    0x8B, 0x81, 0xD4, 0x00, 0x00, 0x00, 0xFF, 0xC8,
    0x39, 0xC2, 0x41, 0x89, 0xC1, 0x44, 0x0F, 0x4C,
];

// `CTransmission::Update` physics call site (inside `VehicleEngineComponent::Update` 0x5198890).
const TRANS_UPDATE_CALL_RVA: u32 = 0x0519_8B80;
const TRANS_UPDATE_CALL_ORIG_BYTES: [u8; 5] = [0xE8, 0x6B, 0x0D, 0x00, 0x00];
const TRANS_UPDATE_ORIG_RVA: u32 = 0x0519_98F0;
const TRANS_UPDATE_ORIG_SIG: &[u8] = &[
    0x56, 0x48, 0x83, 0xEC, 0x70, 0xC5, 0x78, 0x29,
    0x4C, 0x24, 0x60, 0xC5, 0x78, 0x29, 0x44, 0x24,
];

// VehicleEngineComponent (`VEHICLE_PART_HEALTH` 0x0505_72A0): `+0xF0` points to live `CEngine`.
const GET_ENG_COMP_RVA: u32 = 0x0505_72A0;
const GET_ENG_COMP_SIG: &[u8] = &[
    0x89, 0xC8, 0x25, 0x00, 0x00, 0x3E, 0x00, 0x3D,
    0x00, 0x00, 0x04, 0x00, 0x75, 0x3A, 0x81, 0xE1,
];
const ENG_COMP_CENGINE_OFF: usize = 0xF0;
const CENGINE_OMEGA_OFF: usize = 0x34;      // f32 rad/s (live engine speed)
const CENGINE_MAX_OMEGA_OFF: usize = 0x70;  // f32 rad/s (redline)
const CENGINE_IDLE_OMEGA_OFF: usize = 0x74; // f32 rad/s (idle)
const RAD_S_TO_RPM: f32 = 9.549_296_6;      // 60 / (2 * pi), verified at 0x615d520

// v0.4.8 engine audio. The engine sound reads its inputs once per update from a snapshot built by
// `0x0083_E8E0` (revs from `CEngine::omega`/idle/redline, clutch, brake, gear, and the throttle
// from `VehicleControl_GetThrottle` = the `KEY_THROTTLE` channel, called twice). In Neutral /
// clutch-in the mod holds that channel at 0 (no creep), so the sound stayed off-throttle. Only these
// two calls are redirected: physics and every other reader still see 0.
const GET_THROTTLE_RVA: u32 = 0x04EC_2D60;
const GET_THROTTLE_SIG: &[u8] = &[
    0x48, 0x83, 0xEC, 0x28, 0x48, 0x8D, 0x54, 0x24, 0x20, 0x49, 0xB8, 0x00, 0x00, 0x00, 0x00, 0xDC,
    0x51, 0x01, 0xEA,
];
const AUDIO_THROTTLE_CALL_RVAS: [u32; 2] = [0x0083_E959, 0x0083_E966];
const AUDIO_THROTTLE_CALL_ORIG: [[u8; 5]; 2] =
    [[0xE8, 0x02, 0x44, 0x68, 0x04], [0xE8, 0xF5, 0x43, 0x68, 0x04]];
/// `mov rcx,rax; mov rbx,rax; call GetThrottle; mov rcx,rbx; vmovss [rsi+8],xmm0; call
/// GetThrottle; mov rcx,rbx; vmovss [rsi+0xC],xmm0` inside the snapshot builder.
const AUDIO_SNAPSHOT_SIG_RVA: u32 = 0x0083_E953;
const AUDIO_SNAPSHOT_SIG: &[u8] = &[
    0x48, 0x89, 0xC1, 0x48, 0x89, 0xC3, 0xE8, 0x02, 0x44, 0x68, 0x04, 0x48, 0x89, 0xD9, 0xC5, 0xFA,
    0x11, 0x46, 0x08, 0xE8, 0xF5, 0x43, 0x68, 0x04, 0x48, 0x89, 0xD9, 0xC5, 0xFA, 0x11, 0x46, 0x0C,
];
/// The game's own vehicle exhaust event entry (`0x0453_4990(CVehicle*, event hash)`): audio entity
/// -> its `engine` sound -> one-shot `0x0084_07B0` (the game's 61-frame cooldown applies). The
/// game's event dispatcher sends `backfire` here.
const EXHAUST_EVENT_RVA: u32 = 0x0453_4990;
const EXHAUST_EVENT_SIG: &[u8] = &[
    0x56, 0x48, 0x83, 0xEC, 0x20, 0x48, 0x85, 0xC9, 0x74, 0x2D, 0x8B, 0x89, 0x9C, 0x00, 0x00, 0x00,
];
const JOAAT_BACKFIRE: u32 = 0x5F6B_9093;
/// v0.4.20: direct engine one-shot audio entry (`audEngine_PlayOneShot`) + `audSoundInitParams`
/// ctor/dtor so the Jake brake can boost backfire gain (`+12 dB` via `params + 0x14C`, clamped by
/// the engine's `[-300, +24]` dB setter) and layer multiple overlapping shots past the 61-frame
/// per-engine cooldown (`aud_engine + 0x210`).
const AUDIO_ENTITY_FROM_ID_RVA: u32 = 0x0506_C3D0;
const AUDIO_ENTITY_FROM_ID_SIG: &[u8] = &[0xE9, 0x4B, 0x6D, 0xD6, 0xFF];
const AUDIO_VEH_FROM_ENTITY_RVA: u32 = 0x007A_0C50;
const AUDIO_VEH_FROM_ENTITY_SIG: &[u8] = &[
    0x48, 0x83, 0xEC, 0x28, 0x48, 0x85, 0xC9, 0x75, 0x07, 0x31, 0xC0, 0x48, 0x83, 0xC4, 0x28, 0xC3,
];
const AUD_ENGINE_PLAY_ONESHOT_RVA: u32 = 0x0084_07B0;
const AUD_ENGINE_PLAY_ONESHOT_SIG: &[u8] = &[
    0x41, 0x57, 0x41, 0x56, 0x41, 0x54, 0x56, 0x57, 0x55, 0x53, 0x48, 0x81, 0xEC, 0xF0, 0x03, 0x00,
];
const AUD_INIT_PARAMS_CTOR_RVA: u32 = 0x052B_3070;
const AUD_INIT_PARAMS_CTOR_SIG: &[u8] = &[
    0x56, 0x57, 0x48, 0x83, 0xEC, 0x28, 0xC5, 0xFA, 0x10, 0x0D, 0x5A, 0x3E, 0xD1, 0x00, 0xC5, 0xF8,
];
const AUD_INIT_PARAMS_DTOR_RVA: u32 = 0x04DE_1380;
const AUD_INIT_PARAMS_DTOR_SIG: &[u8] = &[0xE9, 0x0B, 0x00, 0x00, 0x00];
const AUDIO_FRAME_RVA: u32 = 0x0ABB_EF40;
const AUD_VEH_ENGINE_OFF: usize = 0x68;
const AUD_ENGINE_ACTIVE_COUNT_OFF: usize = 0x1F4;
const AUD_ENGINE_COOLDOWN_FRAME_OFF: usize = 0x210;
const AUD_INIT_PARAMS_VOL_OFF: usize = 0x14C;
const AUD_INIT_PARAMS_DTOR_OFF: usize = 0x37A;
/// Volume boost (dB) on Jake brake backfire one-shots (game setter clamps to `[-300, +24]`).
const JAKE_BACKFIRE_GAIN_DB: f32 = 12.0;
/// Simultaneous layered backfire one-shots fired per Jake brake pulse (+6 dB acoustic layering).
const JAKE_BACKFIRE_LAYERS: u32 = 2;

/// v0.4.20: per-vehicle component holding the 8-byte ASCII license plate string at `+0x508`
/// (`sub_144E681D0(entity_id)` -> `comp + 0x508`), used for per-car gearbox upgrade persistence.
const VEH_PLATE_COMP_RVA: u32 = 0x04E6_81D0;
const VEH_PLATE_COMP_SIG: &[u8] = &[
    0xB8, 0x11, 0x05, 0x00, 0x00, 0x48, 0x8D, 0x15, 0xD4, 0x71, 0xD5, 0x05, 0xC4, 0xE2, 0x78, 0xF7,
];
const VEH_PLATE_TEXT_OFF: usize = 0x508;
/// v0.4.9 roll coal. The car exhaust effects (per exhaust bone; builders `0x0039_6510`, offset id
/// 69, and `0x0039_6900`, id 149, run from the vehicle vfx update `0x0523_0810`) read the throttle
/// from `VehicleControl_GetThrottle`, the `KEY_THROTTLE` channel the mod holds at 0 in Neutral /
/// clutch-in. Without the slip flag the evolution is |throttle| (the Bison's effect 69, measured
/// headless). Effects whose data sets the slip flag (exhaust info `+0x20` / `+0x24` == 1) instead
/// get 1.0 only while |throttle| > 0.5 AND the clutch (transmission component `+0x68`) is between
/// 0.5 and 1.0, i.e. a slipping clutch on a hard launch.
/// The mod redirects only these reads: the four throttle calls, and the two transmission lookups of
/// the slip rule (they get a stand-in whose clutch is slipping). Physics never sees either.
const EXHAUST_THROTTLE_CALL_RVAS: [u32; 4] = [0x0039_66C6, 0x0039_67FF, 0x0039_6B18, 0x0039_6BAF];
const EXHAUST_THROTTLE_CALL_ORIG: [[u8; 5]; 4] = [
    [0xE8, 0x95, 0xC6, 0xB2, 0x04],
    [0xE8, 0x5C, 0xC5, 0xB2, 0x04],
    [0xE8, 0x43, 0xC2, 0xB2, 0x04],
    [0xE8, 0xAC, 0xC1, 0xB2, 0x04],
];
/// `mov ecx,<id>; call GetControl; mov rcx,rax` before each throttle call (10 bytes back).
const EXHAUST_THROTTLE_SIGS: [[u8; 15]; 4] = [
    [0x89, 0xE9, 0xE8, 0x4D, 0xC6, 0xB2, 0x04, 0x48, 0x89, 0xC1, 0xE8, 0x95, 0xC6, 0xB2, 0x04],
    [0x89, 0xC6, 0xE8, 0x14, 0xC5, 0xB2, 0x04, 0x48, 0x89, 0xC1, 0xE8, 0x5C, 0xC5, 0xB2, 0x04],
    [0x89, 0xC6, 0xE8, 0xFB, 0xC1, 0xB2, 0x04, 0x48, 0x89, 0xC1, 0xE8, 0x43, 0xC2, 0xB2, 0x04],
    [0x89, 0xD9, 0xE8, 0x64, 0xC1, 0xB2, 0x04, 0x48, 0x89, 0xC1, 0xE8, 0xAC, 0xC1, 0xB2, 0x04],
];
const EXHAUST_TRANS_CALL_RVAS: [u32; 2] = [0x0039_67ED, 0x0039_6B06];
const EXHAUST_TRANS_CALL_ORIG: [[u8; 5]; 2] = [[0xE8, 0x6E, 0x00, 0xCC, 0x04], [0xE8, 0x55, 0xFD, 0xCB, 0x04]];
/// `mov ecx,<id>; call GetTransmission; mov ecx,<id>; mov r14,rax; call GetControl` (2 bytes back).
const EXHAUST_TRANS_SIGS: [[u8; 13]; 2] = [
    [0x89, 0xE9, 0xE8, 0x6E, 0x00, 0xCC, 0x04, 0x89, 0xE9, 0x49, 0x89, 0xC6, 0xE8],
    [0x89, 0xD9, 0xE8, 0x55, 0xFD, 0xCB, 0x04, 0x89, 0xD9, 0x49, 0x89, 0xC6, 0xE8],
];
/// The slip rule reads only `+0x68` of the component (`CTransmission` clutch at `+0x58`); the stand-in's clutch sits in (0.5, 1.0).
const SLIP_CLUTCH: f32 = 0.75;
/// Roll coal needs this much free-rev throttle (the game's own slip rule uses > 0.5).
const ROLL_COAL_MIN_THROTTLE: f32 = 0.55;
/// v0.4.10 menu "Roll Coal": Off (game's own smoke), Free-rev only (0.4.9), Load-based (default).
const ROLL_COAL_OFF: u8 = 0;
const ROLL_COAL_FREE_REV: u8 = 1;
const ROLL_COAL_LOAD: u8 = 2;
/// v0.4.10 menu "Smoke Intensity" steps (percent of the smoke value the exhaust effect gets).
const SMOKE_INTENSITY_STEPS: [u32; 6] = [25, 50, 75, 100, 150, 200];
/// Engine load: acceleration demand (measured forward acceleration plus g * slope) that counts as
/// full load. About 0.4 g, a hard launch for a road car.
const LOAD_ACCEL_REF: f32 = 4.0;
/// Load below this gives no smoke (light cruising); the rest is stretched over 0..1.
const LOAD_SMOKE_FLOOR: f32 = 0.18;
/// Forward acceleration low-pass time constant (s); the physics step is ~16 ms and noisy.
const LOAD_ACCEL_TAU_S: f32 = 0.25;
/// In-gear smoke smoothing: rise / fall time constants (s). Fall is short so a lift-off clears it.
const SMOKE_RISE_TAU_S: f32 = 0.08;
const SMOKE_FALL_TAU_S: f32 = 0.12;
/// The exhaust effects use the published load only while the gearbox hook refreshed it this recently.
const SMOKE_LOAD_FRESH_MS: u64 = 250;
/// `smoke load=` log line period while the load-based smoke is active.
const SMOKE_LOG_PERIOD_MS: u64 = 1000;
/// Lift-off pop: armed once the throttle reached this while free-revving...
const POP_ARM_THROTTLE: f32 = 0.5;
/// ...fires when it drops to this...
const POP_LIFT_THROTTLE: f32 = 0.15;
/// ...while the revs are still at least this share of the rev range.
const POP_MIN_REV_RATIO: f32 = 0.45;
/// At most one mod-triggered pop per this long (the game's own cooldown is ~1 s at 60 fps).
const POP_COOLDOWN_MS: u64 = 900;

// ---------------------------------------------------------------------------
// Shared atomic state between 60 Hz UI/input tick and physics-thread hook
// ---------------------------------------------------------------------------

const HOOK_MODE_OFF: u8 = 0;
const HOOK_MODE_DISENGAGED: u8 = 1; // Neutral / Clutch held / Shift cut / Stalled
const HOOK_MODE_LOCKED_GEAR: u8 = 2; // Locked in Reverse (rev_idx) or Forward (1..=top_gear)
/// Automatic mode `D` / `2`: the game's own gearbox shifts inside `1..=HOOK_AUTO_RANGE_TOP`.
const HOOK_MODE_AUTO_RANGE: u8 = 3;

const CTRL_OVERRIDE_OFF: u8 = 0;
const CTRL_OVERRIDE_FORCE: u8 = 1; // Intercept both KEY_THROTTLE and KEY_BRAKE synchronously
const CTRL_OVERRIDE_THROTTLE_ONLY: u8 = 2; // Intercept KEY_THROTTLE only (rev-limiter cut / stall)

static TARGET_TRANS_PTR: AtomicUsize = AtomicUsize::new(0);
static TARGET_CTRL_PTR: AtomicUsize = AtomicUsize::new(0);
static HOOK_CENGINE_PTR: AtomicUsize = AtomicUsize::new(0);
static HOOK_MODE: AtomicU8 = AtomicU8::new(HOOK_MODE_OFF);
static HOOK_PREV_MODE: AtomicU8 = AtomicU8::new(HOOK_MODE_OFF);
static HOOK_TARGET_GEAR: AtomicI32 = AtomicI32::new(1);
static HOOK_IS_REVERSE: AtomicBool = AtomicBool::new(false);
static HOOK_NEUTRAL_HOLD_GEAR: AtomicI32 = AtomicI32::new(1);
static HOOK_FREE_REV_ACTIVE: AtomicBool = AtomicBool::new(false);
static HOOK_FREE_REV_THROTTLE_BITS: AtomicU32 = AtomicU32::new(0);
static HOOK_FREE_REV_OMEGA_BITS: AtomicU32 = AtomicU32::new(0);
static HOOK_FREE_REV_LAST_MS: AtomicU64 = AtomicU64::new(0);
static HOOK_FREE_REV_BOUNCE_MS: AtomicU64 = AtomicU64::new(0);
static HOOK_REV_LIMITER_ENABLED: AtomicBool = AtomicBool::new(true);
static HOOK_CTRL_MODE: AtomicU8 = AtomicU8::new(CTRL_OVERRIDE_OFF);
static HOOK_CMD_THROTTLE: AtomicU32 = AtomicU32::new(0);
static HOOK_CMD_BRAKE: AtomicU32 = AtomicU32::new(0);
static HOOK_INSTALLED: AtomicBool = AtomicBool::new(false);
/// v0.4.17: when `simulation_tick` last ran (0: never). The menu and the watchdog re-arm the tick
/// when it has gone quiet while the mod is on.
static SIM_TICK_MS: AtomicU64 = AtomicU64::new(0);
/// v0.4.17: when the game last called the gearbox hook (any vehicle).
static HOOK_CALL_MS: AtomicU64 = AtomicU64::new(0);
/// How long the drive tick may go without running before it is re-armed.
const TICK_STALE_MS: u64 = 2_000;
/// How long the gearbox hook may go uncalled while the player drives a car the mod controls.
const HOOK_STALE_MS: u64 = 3_000;
static AUDIO_HOOK_INSTALLED: AtomicBool = AtomicBool::new(false);
/// v0.4.9: the exhaust-effect (roll coal) redirects are in place.
static EXHAUST_FX_HOOK_INSTALLED: AtomicBool = AtomicBool::new(false);
/// v0.4.10: menu "Roll Coal" (`ROLL_COAL_*`).
static ROLL_COAL_MODE: AtomicU8 = AtomicU8::new(ROLL_COAL_LOAD);
/// v0.4.10: menu "Smoke Intensity" in percent.
static SMOKE_INTENSITY_PCT: AtomicU32 = AtomicU32::new(100);
/// v0.4.10 engine load, written by the gearbox hook every physics step for the player's car.
static SMOKE_LOAD_BITS: AtomicU32 = AtomicU32::new(0);
/// Smoothed smoke value (after the floor and the intensity) the exhaust effects get in gear.
static SMOKE_OUT_BITS: AtomicU32 = AtomicU32::new(0);
static SMOKE_LOAD_MS: AtomicU64 = AtomicU64::new(0);
/// Time of the last acceleration / smoothing sample (the hook runs several sub-steps per ms tick).
static SMOKE_SAMPLE_MS: AtomicU64 = AtomicU64::new(0);
static SMOKE_PREV_SPEED_BITS: AtomicU32 = AtomicU32::new(0);
static SMOKE_ACCEL_BITS: AtomicU32 = AtomicU32::new(0);
/// For the `smoke load=` line: physics throttle, rev ratio, gear, slope term (m/s^2), clutch.
static SMOKE_DBG_THROTTLE_BITS: AtomicU32 = AtomicU32::new(0);
static SMOKE_DBG_RPM_BITS: AtomicU32 = AtomicU32::new(0);
static SMOKE_DBG_GEAR: AtomicI32 = AtomicI32::new(0);
static SMOKE_DBG_GRADE_BITS: AtomicU32 = AtomicU32::new(0);
static SMOKE_DBG_CLUTCH_BITS: AtomicU32 = AtomicU32::new(0);
/// What `VehicleControl_GetThrottle` returned at the last exhaust read for the player's car.
static SMOKE_DBG_FX_REAL_BITS: AtomicU32 = AtomicU32::new(0);
/// Exhaust reads / slip stand-ins since the last `smoke load=` line.
static SMOKE_LOG_READS: AtomicU32 = AtomicU32::new(0);
static SMOKE_LOG_SLIP: AtomicU32 = AtomicU32::new(0);
static SMOKE_LOG_LAST_MS: AtomicU64 = AtomicU64::new(0);
/// Peak engine load during the current free-rev, and per release (x100).
static HOOK_LOAD_PEAK_BITS: AtomicU32 = AtomicU32::new(0);
static HOOK_REV_RELEASE_LOAD: AtomicU32 = AtomicU32::new(0);
/// v0.4.9: stand-in transmission component for the exhaust slip rule (only `+0x68` is read).
#[repr(C, align(16))]
struct SlipStandIn([f32; 32]);
static SLIP_STAND_IN: SlipStandIn = {
    let mut a = [0.0f32; 32];
    a[0x68 / 4] = SLIP_CLUTCH;
    SlipStandIn(a)
};
/// v0.4.9: slip-rule lookups that got the stand-in during the current free-rev (for the log).
static HOOK_EXHAUST_SLIP_READS: AtomicU32 = AtomicU32::new(0);
/// v0.4.9: highest throttle the exhaust effect got during the current free-rev (for the log).
static HOOK_EXHAUST_FX_THROTTLE_PEAK_BITS: AtomicU32 = AtomicU32::new(0);
/// v0.4.9: how many times the game's exhaust effect read the player's throttle (proves it runs).
static HOOK_EXHAUST_FX_READS: AtomicU32 = AtomicU32::new(0);
/// Highest throttle the engine sound was given by the free-rev override since the throttle went
/// down (f32 bits); moved to `HOOK_REV_RELEASE_AUDIO` with the `free-rev release` trace.
static HOOK_AUDIO_THROTTLE_PEAK_BITS: AtomicU32 = AtomicU32::new(0);
static HOOK_REV_RELEASE_AUDIO: AtomicU32 = AtomicU32::new(0);
/// v0.4.9: exhaust effect's peak throttle (x100) and its reads of the player's car, per release.
static HOOK_REV_RELEASE_SMOKE: AtomicU32 = AtomicU32::new(0);
static HOOK_REV_RELEASE_SMOKE_READS: AtomicU32 = AtomicU32::new(0);
static HOOK_REV_RELEASE_SLIP_READS: AtomicU32 = AtomicU32::new(0);
static POP_SEQ: AtomicU32 = AtomicU32::new(0);
static CTRL_HOOK_INSTALLED: AtomicBool = AtomicBool::new(false);
static ORIG_SET_CHAN: AtomicUsize = AtomicUsize::new(0);

// 60 Hz physics-thread controller polling & suppression state (immune to VIper's ~4 Hz home-thread
// `ThreadGate` scheduling gaps, so quick DualSense taps fire on frame 0 and headlights/melee/gas
// suppression stays active on 100% of frames).
static HOOK_CTRL_PRESET: AtomicU8 = AtomicU8::new(0);
static HOOK_CTRL_CLUTCH: AtomicU8 = AtomicU8::new(0);
static HOOK_MANUAL_CLUTCH: AtomicBool = AtomicBool::new(false);
static HOOK_AUTO_CLUTCH_ARMED: AtomicBool = AtomicBool::new(true);
static HOOK_DRIVER_ARMED: AtomicBool = AtomicBool::new(false);
/// v0.4.1: the driver counts as armed until this time (`now + ARMED_GRACE_MS` on every tick that
/// saw a weapon), so the ~4 Hz home-thread armed check can never let a drive-by press slip through.
static HOOK_ARMED_UNTIL_MS: AtomicU64 = AtomicU64::new(0);
/// v0.4.1: drive-by aim (`INPUT_VEH_AIM`) is held right now (60 Hz), counted as armed.
static HOOK_AIM_INTENT: AtomicBool = AtomicBool::new(false);
/// v0.4.5: drive-by aim (L1) counts as armed until this time (see [`AIM_GRACE_MS`]).
static HOOK_AIM_UNTIL_MS: AtomicU64 = AtomicU64::new(0);
/// v0.4.1: the clutch press currently held started (or ran into) an armed moment: it is ignored
/// until every clutch input is released.
static HOOK_CLUTCH_PRESS_IGNORED: AtomicBool = AtomicBool::new(false);
/// v0.4.2: name controller buttons the PlayStation way (DualSense Options / PlayStation prompts
/// mod is running), refreshed every [`PS_NAMES_CHECK_MS`] on the home thread.
static PS_NAMES: AtomicBool = AtomicBool::new(false);
/// v0.4.6 free-rev throttle trace: bumped by the 60 Hz poller each time the throttle goes down
/// while disengaged (Neutral / clutch in), with the throttle sources packed by [`rev_trace_bits`];
/// logged on the home thread.
static HOOK_REV_TRACE_SEQ: AtomicU32 = AtomicU32::new(0);
static HOOK_REV_TRACE_LOGGED: AtomicU32 = AtomicU32::new(0);
static HOOK_REV_TRACE_BITS: AtomicU64 = AtomicU64::new(0);
static HOOK_REV_TRACE_PREV: AtomicBool = AtomicBool::new(false);
/// Highest free-rev `CEngine::omega` (f32 bits) since the throttle went down; on release the
/// poller moves it to `HOOK_REV_RELEASE_RPM` and bumps `HOOK_REV_RELEASE_SEQ` (logged as
/// `free-rev release #N: peak_rpm=...`, so a trace shows whether the engine really revved).
static HOOK_REV_PEAK_OMEGA_BITS: AtomicU32 = AtomicU32::new(0);
static HOOK_REV_RELEASE_RPM: AtomicU32 = AtomicU32::new(0);
static HOOK_REV_RELEASE_SEQ: AtomicU32 = AtomicU32::new(0);
static HOOK_REV_RELEASE_LOGGED: AtomicU32 = AtomicU32::new(0);
/// v0.4.2 clutch-press trace: bumped by the 60 Hz poller on every new clutch press, with the
/// sources and armed signals of that press in [`HOOK_CLUTCH_TRACE_BITS`]; logged on the home thread.
static HOOK_CLUTCH_TRACE_SEQ: AtomicU32 = AtomicU32::new(0);
static HOOK_CLUTCH_TRACE_BITS: AtomicU32 = AtomicU32::new(0);
static HOOK_CLUTCH_TRACE_PREV_DOWN: AtomicBool = AtomicBool::new(false);
static HOOK_CLUTCH_TRACE_LOGGED: AtomicU32 = AtomicU32::new(0);
static PS_NAMES_CHECKED_MS: AtomicU64 = AtomicU64::new(0);
/// How often the running mods are checked for a PlayStation controller mod.
const PS_NAMES_CHECK_MS: u64 = 2000;
/// Bus names of the mods that mean a PlayStation controller (DualSense Options, and the older
/// PlayStation Button Prompts it absorbed).
const PS_CONTROLLER_MODS: [&str; 2] = ["viper-dualsense-options", "viper-ps-button-prompts"];
/// Automatic transmission mode active (selector P/R/N/D/2/1 instead of manual gears).
static HOOK_AUTO_MODE: AtomicBool = AtomicBool::new(false);
/// Automatic selector position (`AutoSel as u8`) for the 60 Hz HUD push.
static HOOK_AUTO_SEL: AtomicU8 = AtomicU8::new(2);
/// Highest logical forward gear the game's gearbox may pick in `HOOK_MODE_AUTO_RANGE`.
static HOOK_AUTO_RANGE_TOP: AtomicI32 = AtomicI32::new(8);
static HOOK_TOP_GEAR: AtomicI32 = AtomicI32::new(6);
static HOOK_REV_IDX: AtomicI32 = AtomicI32::new(0);
static HOOK_FIRST_FWD_IDX: AtomicI32 = AtomicI32::new(1);
static HOOK_LOGICAL_GEAR: AtomicI32 = AtomicI32::new(1);
static HOOK_CTRL_POLL_LAST_MS: AtomicU64 = AtomicU64::new(0);
static HOOK_CTRL_PREV_UP: AtomicBool = AtomicBool::new(false);
static HOOK_CTRL_PREV_DOWN: AtomicBool = AtomicBool::new(false);
static HOOK_CTRL_UP_SINCE: AtomicU64 = AtomicU64::new(0);
static HOOK_CTRL_DOWN_SINCE: AtomicU64 = AtomicU64::new(0);
static HOOK_LAST_CTRL_SHIFT_MS: AtomicU64 = AtomicU64::new(0);
static HOOK_PENDING_SHIFT_DELTA: AtomicI32 = AtomicI32::new(0);
static HOOK_CTRL_CLUTCH_HELD: AtomicBool = AtomicBool::new(false);

// 60 Hz physics-thread Launch Bite / Clutch-Drop RPM preservation state.
static HOOK_LAUNCH_BITE_MODE: AtomicU8 = AtomicU8::new(2); // 0=Off, 1=Normal, 2=Aggressive
static HOOK_LAUNCH_START_MS: AtomicU64 = AtomicU64::new(0);
static HOOK_LAUNCH_UNTIL_MS: AtomicU64 = AtomicU64::new(0);
static HOOK_LAUNCH_REV_RATIO_BITS: AtomicU32 = AtomicU32::new(0);
static HOOK_LAUNCH_DIR: AtomicI32 = AtomicI32::new(0); // +1 = 1st gear, -1 = Reverse, 0 = inactive
static HOOK_LAST_REV_RATIO_BITS: AtomicU32 = AtomicU32::new(0);
static HOOK_LAST_REV_MS: AtomicU64 = AtomicU64::new(0);

// 60 Hz physics-thread vehicle motion, clutch-creep, burnout & keyboard-clutch state.
static TARGET_VEH_PTR: AtomicUsize = AtomicUsize::new(0);
static TARGET_VEH_SLOT: AtomicU32 = AtomicU32::new(0);
static HOOK_CLUTCH_CREEP_MODE: AtomicU8 = AtomicU8::new(2); // 0=Off, 1=Gentle, 2=Normal, 3=Strong
static HOOK_CREEP_ACTIVE: AtomicBool = AtomicBool::new(false);
static HOOK_SHIFT_THROTTLE_CUT: AtomicBool = AtomicBool::new(true);
static HOOK_STALLED: AtomicBool = AtomicBool::new(false);
/// v0.4.19 Jake brake: the setting ([`JakeBrakeMode`] as u8), whether it is braking now, when the
/// current brake started (0: not braking), the physics frame it last ran, and the speed it took
/// off in the current brake (f32 bits, m/s) plus the speed it started at (f32 bits), for the log.
static HOOK_JAKE_MODE: AtomicU8 = AtomicU8::new(0);
static HOOK_JAKE_ACTIVE: AtomicBool = AtomicBool::new(false);
static HOOK_JAKE_SINCE_MS: AtomicU64 = AtomicU64::new(0);
static HOOK_JAKE_LAST_MS: AtomicU64 = AtomicU64::new(0);
static HOOK_JAKE_DV_BITS: AtomicU32 = AtomicU32::new(0);
static HOOK_JAKE_START_SPEED_BITS: AtomicU32 = AtomicU32::new(0);
static HOOK_JAKE_SPEED_BITS: AtomicU32 = AtomicU32::new(0);
/// When the last brake started and its last braking frame (ms), for the log's duration.
static HOOK_JAKE_START_MS: AtomicU64 = AtomicU64::new(0);
static HOOK_JAKE_END_MS: AtomicU64 = AtomicU64::new(0);
static HOOK_ENGINE_OFF: AtomicBool = AtomicBool::new(false);
static HOOK_AIRBORNE: AtomicBool = AtomicBool::new(false);
static HOOK_SHIFT_CUT_UNTIL_MS: AtomicU64 = AtomicU64::new(0);
static HOOK_CLUTCH_LATCH_UNTIL_MS: AtomicU64 = AtomicU64::new(0);
static HOOK_BOUND_CLUTCH_KEY0: AtomicU8 = AtomicU8::new(0);
static HOOK_BOUND_CLUTCH_KEY1: AtomicU8 = AtomicU8::new(0);
static HOOK_BURNOUT_ACTIVE: AtomicBool = AtomicBool::new(false);
static HOOK_BURNOUT_REV_RATIO_BITS: AtomicU32 = AtomicU32::new(0);
static HOOK_FWD_SPEED_BITS: AtomicU32 = AtomicU32::new(0);
static HOOK_FWD_Z_BITS: AtomicU32 = AtomicU32::new(0);
static HOOK_LAST_THROTTLE_IN_BITS: AtomicU32 = AtomicU32::new(0);
static HOOK_LAST_BRAKE_IN_BITS: AtomicU32 = AtomicU32::new(0);
static HOOK_LAST_HANDBRAKE: AtomicBool = AtomicBool::new(false);
static HOOK_ANY_CLUTCH_HELD: AtomicBool = AtomicBool::new(false);
// v0.4.22: external analog clutch pedal fed by wheel mods via `set_clutch(amount: 0.0..=1.0)`.
// Stale values expire automatically after `EXT_CLUTCH_TTL_MS` so unloading a wheel mod can never
// leave the clutch stuck disengaged.
static HOOK_EXT_CLUTCH_BITS: AtomicU32 = AtomicU32::new(0);
static HOOK_EXT_CLUTCH_MS: AtomicU64 = AtomicU64::new(0);

// 60 Hz live tachometer telemetry & exponential smoothing state shared between
// `hooked_transmission_update` (60 Hz physics thread) and `update_hud` (home thread).
static HOOK_LIVE_RPM_NORM_BITS: AtomicU32 = AtomicU32::new(0);
static HOOK_LIVE_RPM_BITS: AtomicU32 = AtomicU32::new(0);
static HOOK_LIVE_SPEED_MPS_BITS: AtomicU32 = AtomicU32::new(0);
static HOOK_LIVE_RPM_MS: AtomicU64 = AtomicU64::new(0);
static HOOK_LIVE_RPM_SEQ: AtomicU64 = AtomicU64::new(0);
static HOOK_SMOOTH_RPM_BITS: AtomicU32 = AtomicU32::new(0);
static HOOK_SMOOTH_LAST_MS: AtomicU64 = AtomicU64::new(0);
static HOOK_HUD_PUSH_LAST_MS: AtomicU64 = AtomicU64::new(0);
static HOOK_HUD_RESET_SMOOTH: AtomicBool = AtomicBool::new(true);
static HOOK_HUD_VISIBLE: AtomicBool = AtomicBool::new(false);
static HOOK_HUD_SPEED_UNITS: AtomicU8 = AtomicU8::new(0);
// Per-vehicle active omega bounds from `CTransmission::Update` + observed peak rev-cut omega,
// reset on vehicle change so low-rev trucks, sports cars, and high-rev bikes each map their
// real rev-limiter cleanly onto the tachometer's visual redline zone.
static HOOK_TRANS_IDLE_OMEGA_BITS: AtomicU32 = AtomicU32::new(0);
static HOOK_TRANS_MAX_OMEGA_BITS: AtomicU32 = AtomicU32::new(0);
static HOOK_OBSERVED_PEAK_OMEGA_BITS: AtomicU32 = AtomicU32::new(0);

// Thread-safe slot for the Scaleform tachometer movie so `hooked_transmission_update` can push
// silky-smooth 60 Hz RPM/speed/gear updates with a non-blocking try-lock while lifecycle actions
// (`load_bytes`, `show`, `hide`, `setLayout`, `park`) stay serialized on the home thread.
struct HudMovieSlot(UnsafeCell<Option<ui::Movie>>);
unsafe impl Sync for HudMovieSlot {}

static HUD_MOVIE_LOCK: AtomicBool = AtomicBool::new(false);
static HUD_MOVIE_SLOT: HudMovieSlot = HudMovieSlot(UnsafeCell::new(None));

fn with_hud_movie_blocking<R>(f: impl FnOnce(&mut Option<ui::Movie>) -> R) -> R {
    while HUD_MOVIE_LOCK
        .compare_exchange_weak(false, true, Ordering::Acquire, Ordering::Relaxed)
        .is_err()
    {
        core::hint::spin_loop();
    }
    // SAFETY: `HUD_MOVIE_LOCK` provides exclusive access across threads.
    let res = f(unsafe { &mut *HUD_MOVIE_SLOT.0.get() });
    HUD_MOVIE_LOCK.store(false, Ordering::Release);
    res
}

fn try_with_hud_movie<R>(f: impl FnOnce(&Option<ui::Movie>) -> R) -> Option<R> {
    if HUD_MOVIE_LOCK
        .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
        .is_err()
    {
        return None;
    }
    // SAFETY: `HUD_MOVIE_LOCK` provides exclusive access across threads.
    let res = f(unsafe { &*HUD_MOVIE_SLOT.0.get() });
    HUD_MOVIE_LOCK.store(false, Ordering::Release);
    Some(res)
}

// ---------------------------------------------------------------------------
// Game controls
// ---------------------------------------------------------------------------

const CTRL_VEH_ACCELERATE: Control = Control::named("INPUT_VEH_ACCELERATE");
const CTRL_VEH_BRAKE: Control = Control::named("INPUT_VEH_BRAKE");
const CTRL_VEH_HANDBRAKE: Control = Control::named("INPUT_VEH_HANDBRAKE");
const CTRL_VEH_CIN_CAM: Control = Control::named("INPUT_VEH_CIN_CAM");
const CTRL_VEH_HEADLIGHT: Control = Control::named("INPUT_VEH_HEADLIGHT");
const CTRL_VEH_ROOF: Control = Control::named("INPUT_VEH_ROOF");
const CTRL_VEH_NEXT_RADIO: Control = Control::named("INPUT_VEH_NEXT_RADIO");
const CTRL_VEH_PREV_RADIO: Control = Control::named("INPUT_VEH_PREV_RADIO");
const CTRL_VEH_SELECT_NEXT_WEAPON: Control = Control::named("INPUT_VEH_SELECT_NEXT_WEAPON");
const CTRL_VEH_SELECT_PREV_WEAPON: Control = Control::named("INPUT_VEH_SELECT_PREV_WEAPON");
const CTRL_VEH_DUCK: Control = Control::named("INPUT_VEH_DUCK");
const CTRL_VEH_MELEE_HOLD: Control = Control::named("INPUT_VEH_MELEE_HOLD");
const CTRL_VEH_MELEE_LEFT: Control = Control::named("INPUT_VEH_MELEE_LEFT");
const CTRL_VEH_MELEE_RIGHT: Control = Control::named("INPUT_VEH_MELEE_RIGHT");
const CTRL_VEH_PASSENGER_ATTACK: Control = Control::named("INPUT_VEH_PASSENGER_ATTACK");
const CTRL_MELEE_ATTACK: Control = Control::named("INPUT_MELEE_ATTACK");
const CTRL_MELEE_ATTACK_LIGHT: Control = Control::named("INPUT_MELEE_ATTACK_LIGHT");
const CTRL_MELEE_ATTACK_HEAVY: Control = Control::named("INPUT_MELEE_ATTACK_HEAVY");
const CTRL_MELEE_ATTACK_ALTERNATE: Control = Control::named("INPUT_MELEE_ATTACK_ALTERNATE");
const CTRL_RELOAD: Control = Control::named("INPUT_RELOAD");
const CTRL_VEH_EXIT: Control = Control::named("INPUT_VEH_EXIT");
const CTRL_VEH_RADIO_WHEEL: Control = Control::named("INPUT_VEH_RADIO_WHEEL");
const CTRL_VEH_AIM: Control = Control::named("INPUT_VEH_AIM");
const CTRL_VEH_PASSENGER_AIM: Control = Control::named("INPUT_VEH_PASSENGER_AIM");
const CTRL_VEH_ATTACK: Control = Control::named("INPUT_VEH_ATTACK");
const CTRL_VEH_ATTACK2: Control = Control::named("INPUT_VEH_ATTACK2");
const CTRL_VEH_GUN_TRIGGER: Control = Control::named("INPUT_VEH_GUN_TRIGGER");
const CTRL_VEH_HORN: Control = Control::named("INPUT_VEH_HORN");
const CTRL_VEH_SHUFFLE: Control = Control::named("INPUT_VEH_SHUFFLE");
const CTRL_JUMP: Control = Control::named("INPUT_JUMP");
const CTRL_OPEN_TRUNK_MENU: Control = Control::named("INPUT_OPEN_VEHICLE_TRUNK_MENU"); // L1 hold
const CTRL_FRONTEND_LB: Control = Control::named("INPUT_FRONTEND_LB");
const CTRL_FRONTEND_RB: Control = Control::named("INPUT_FRONTEND_RB");
const CTRL_FRONTEND_LT: Control = Control::named("INPUT_FRONTEND_LT");
const CTRL_FRONTEND_RT: Control = Control::named("INPUT_FRONTEND_RT");
/// v0.4.6: R2 in a car also drives these (measured on the game's pad path), and the mod never
/// disables them, so they keep reading while `INPUT_VEH_ACCELERATE` is disabled.
const CTRL_VEH_FLY_THROTTLE_UP: Control = Control::named("INPUT_VEH_FLY_THROTTLE_UP");
const CTRL_CONTEXT_RT: Control = Control::named("INPUT_CONTEXT_RT");
const CTRL_VEH_CAR_ACCELERATE: Control = Control::named("INPUT_VEH_CAR_ACCELERATE");
const CTRL_FRONTEND_UP: Control = Control::named("INPUT_FRONTEND_UP");
const CTRL_FRONTEND_DOWN: Control = Control::named("INPUT_FRONTEND_DOWN");
const CTRL_FRONTEND_LEFT: Control = Control::named("INPUT_FRONTEND_LEFT");
const CTRL_FRONTEND_RIGHT: Control = Control::named("INPUT_FRONTEND_RIGHT");
const CTRL_FRONTEND_CANCEL: Control = Control::named("INPUT_FRONTEND_CANCEL"); // Circle / B
const CTRL_FRONTEND_X: Control = Control::named("INPUT_FRONTEND_X");           // Square / X
const CTRL_PHONE: Control = Control::named("INPUT_PHONE");                     // D-Pad Up (gameplay)
const CTRL_HUD_SPECIAL: Control = Control::named("INPUT_HUD_SPECIAL");         // D-Pad Down (gameplay)

// XInput gamepad button masks (`XINPUT_GAMEPAD::wButtons`).
const XINPUT_DPAD_UP: u16 = 0x0001;
const XINPUT_DPAD_DOWN: u16 = 0x0002;
const XINPUT_DPAD_LEFT: u16 = 0x0004;
const XINPUT_DPAD_RIGHT: u16 = 0x0008;
const XINPUT_LB: u16 = 0x0100;
const XINPUT_RB: u16 = 0x0200;
const XINPUT_B: u16 = 0x2000;
const XINPUT_X: u16 = 0x4000;

// Default `[keys]` entries seeded into `mods/viper_manual_transmission.toml` so VIper Launcher's
// Key Bindings tab displays and allows one-click rebinding of every manual-transmission action.
const DEFAULT_KEY_SHIFT_UP: &str = "PageUp, Shift+PageUp";
const DEFAULT_KEY_SHIFT_DOWN: &str = "PageDown, Shift+PageDown";
const DEFAULT_KEY_CLUTCH: &str = "none";
const DEFAULT_KEY_NEUTRAL: &str = "none";
const DEFAULT_KEY_TRANS_MODE: &str = "End";

// Shift virtual-key codes for hold-to-clutch in Manual Clutch mode.
const VK_SHIFT: usize = 0x10;
const VK_LSHIFT: usize = 0xA0;
const VK_RSHIFT: usize = 0xA1;

// ---------------------------------------------------------------------------
// Simulation constants
// ---------------------------------------------------------------------------

const TICK_MS: u64 = 16;
const DEFAULT_IDLE_RPM: f32 = 900.0;
const DEFAULT_REDLINE_RPM: f32 = 7200.0;
const SHIFT_CUT_MS: u64 = 65;
const CLUTCH_LATCH_MS: u64 = 250;
const SHIFT_DEBOUNCE_MS: u64 = 45;
const EXT_CLUTCH_TTL_MS: u64 = 500;
const EXT_CLUTCH_BITE_START: f32 = 0.10;
const EXT_CLUTCH_STALL_RELIEF: f32 = 0.35;
const EXT_CLUTCH_SHIFT_THRESHOLD: f32 = 0.55;
const EXT_CLUTCH_DISENGAGE_THRESHOLD: f32 = 0.70;
const CTRL_HOLD_PASSTHROUGH_MS: u64 = 300;
const GRIND_FLASH_MS: u64 = 550;
const STALL_HOLD_MS: u64 = 380;
/// v0.4.1: how long the driver keeps counting as armed after the last tick that saw a weapon.
const ARMED_GRACE_MS: u64 = 1500;
/// v0.4.5: L1 aim stays armed this long after release. While L1 is held the game reports no R1 at
/// all (the wheel / aim takes it), so an R1 press held through the aim first shows up in the very
/// tick L1 is let go; the grace makes it a press that started armed, ignored until released.
const AIM_GRACE_MS: u64 = 300;
// Minimum TTL (ms) enforced by `hooked_set_channel` on intercepted `VehicleControl_SetChannel`
// writes (`orig_ttl_ms` can be 0 on native per-frame driver input; clamping below 50 ms would let
// the 0.0 throttle override expire before the next physics sub-step!).
const CHANNEL_OVERRIDE_TTL_MS: i32 = 50;
// Direct channel override TTL (ms) written from `simulation_tick` while disengaged so the 0.0
// throttle lock never expires between ~200-300 ms home-thread ticks (cleared immediately when
// returning to normal in-gear driving).
const DISENGAGED_CHANNEL_TTL_MS: i32 = 350;
// Minimum interval (ms) between 60 Hz physics-thread controller polls inside `hooked_transmission_update`.
const PHYSICS_CTRL_POLL_MIN_MS: u64 = 12;

// Physics QOL constants (Engine Braking, Clutch Creep, Launch Bite).
const DOWNSHIFT_SURGE_MS: u64 = 600;
const ENGINE_BRAKE_MIN_SPEED: f32 = 2.0;

// 60 Hz HUD tachometer smoothing constants.
const TACH_SMOOTH_ATTACK_K: f32 = 28.0; // Fast, responsive rev-up
const TACH_SMOOTH_DECAY_K: f32 = 16.0;  // Silky smooth rev-down
const TACH_SMOOTH_SNAP_DT: f32 = 0.25;  // Snap cleanly on large dt / vehicle switch
const HUD_LIVE_PUSH_MIN_MS: u64 = 16;   // ~60 Hz live Scaleform RPM push cadence
const CREEP_SPEED_FIRST_GENTLE: f32 = 1.0;    // ~3.6 km/h forward in 1st gear
const CREEP_SPEED_REVERSE_GENTLE: f32 = 0.75; // ~2.7 km/h backward in Reverse
const CREEP_SPEED_FIRST_NORMAL: f32 = 1.35;   // ~4.9 km/h forward in 1st gear
const CREEP_SPEED_REVERSE_NORMAL: f32 = 1.0;  // ~3.6 km/h backward in Reverse
const CREEP_SPEED_FIRST_STRONG: f32 = 1.9;    // ~6.8 km/h forward in 1st gear (v0.3.1)
const CREEP_SPEED_REVERSE_STRONG: f32 = 1.4;  // ~5.0 km/h backward in Reverse (v0.3.1)
const LAUNCH_REV_THRESHOLD: f32 = 0.35;
const LAUNCH_REV_FRESH_MS: u64 = 250;
const LAUNCH_DURATION_NORMAL_MS: u64 = 550;
const LAUNCH_DURATION_AGGRESSIVE_MS: u64 = 750;

// HUD status codes (must match movie/Main.hx `update` switch).
const HUD_STATUS_MT: i32 = 0;
const HUD_STATUS_CLUTCH: i32 = 1;
const HUD_STATUS_STALL: i32 = 2;
const HUD_STATUS_GRIND: i32 = 3;

// Menu pages: the main page (master toggle + one row per group), then one page per group.
const PAGE_MAIN: u32 = 0;
const PAGE_GEARBOX: u32 = 1;
const PAGE_CLUTCH: u32 = 2;
const PAGE_CONTROLLER: u32 = 3;
const PAGE_SOUND: u32 = 4;
const PAGE_HUD: u32 = 5;
const PAGE_DEBUG: u32 = 6;
const PAGE_SHOP: u32 = 7;
const PAGE_TRAFFIC: u32 = 8;

/// One setting (or action) row of the menu; where it sits is [`page_items`]'s business, so a row
/// keeps its handler and its saved key wherever it is shown.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Item {
    Enabled,
    ClutchMode,
    AutoClutchArmed,
    ShowHud,
    SpeedUnits,
    RevLimiter,
    ShiftThrottleCut,
    EngineBraking,
    ClutchCreep,
    LaunchBite,
    StallEngine,
    KbPreset,
    CtrlPreset,
    CtrlClutch,
    ResetNeutral,
    TransMode,
    StartGear,
    FreeRevPops,
    RollCoal,
    SmokeIntensity,
    ProbeControls,
    Status,
    RangeSplit,
    GearboxShop,
    BuyRange,
    BuySplitter,
    BuyBoth,
    BuyJakeBrake,
    RemoveUpgrade,
    RemoveJakeBrake,
    RangeNoClutch,
    RangePad,
    SplitPad,
    CyclePad,
    JakeBrake,
    JakeStrength,
    JakeSound,
    TrafficPatient,
    TrafficPatience,
}

/// The group pages listed on the main page, in order: `(page, title)`.
const GROUPS: [(u32, &str); 7] = [
    (PAGE_GEARBOX, "Gearbox & Shifting"),
    (PAGE_CLUTCH, "Clutch"),
    (PAGE_CONTROLLER, "Controller Buttons"),
    (PAGE_SOUND, "Sound & Effects"),
    (PAGE_HUD, "HUD / Tachometer"),
    (PAGE_TRAFFIC, "Traffic (beta)"),
    (PAGE_DEBUG, "Debug"),
];

/// The setting rows of a page, top to bottom (the main page: only its first row; the group rows
/// follow it).
fn page_items(page: u32) -> &'static [Item] {
    match page {
        PAGE_MAIN => &[Item::Enabled],
        PAGE_GEARBOX => &[
            Item::TransMode,
            Item::StartGear,
            Item::RevLimiter,
            Item::ShiftThrottleCut,
            Item::EngineBraking,
            Item::JakeBrake,
            Item::JakeStrength,
            Item::KbPreset,
            Item::RangeSplit,
            Item::GearboxShop,
            Item::RangeNoClutch,
        ],
        PAGE_SHOP => &[
            Item::BuyRange,
            Item::BuySplitter,
            Item::BuyBoth,
            Item::BuyJakeBrake,
            Item::RemoveUpgrade,
            Item::RemoveJakeBrake,
        ],
        PAGE_CLUTCH => &[
            Item::ClutchMode,
            Item::AutoClutchArmed,
            Item::ClutchCreep,
            Item::LaunchBite,
            Item::StallEngine,
        ],
        PAGE_CONTROLLER => &[Item::CtrlPreset, Item::CtrlClutch, Item::RangePad, Item::SplitPad, Item::CyclePad],
        PAGE_SOUND => &[Item::FreeRevPops, Item::JakeSound, Item::RollCoal, Item::SmokeIntensity],
        PAGE_HUD => &[Item::ShowHud, Item::SpeedUnits],
        PAGE_TRAFFIC => &[Item::TrafficPatient, Item::TrafficPatience],
        PAGE_DEBUG => &[Item::ResetNeutral, Item::ProbeControls, Item::Status],
        _ => &[],
    }
}

/// The item a page row shows (`None`: a group row of the main page, or out of range).
fn item_at(page: u32, row: usize) -> Option<Item> {
    page_items(page).get(row).copied()
}

/// The group page a main-page row opens.
fn group_at(row: usize) -> Option<(u32, &'static str)> {
    row.checked_sub(page_items(PAGE_MAIN).len()).and_then(|i| GROUPS.get(i)).copied()
}

/// Control logging from the Debug page (or `probe_controls = true` in the mod's config).
static PROBE_CONTROLS: AtomicBool = AtomicBool::new(false);

// ---------------------------------------------------------------------------
// Low-level verified memory & physics-hook helpers
// ---------------------------------------------------------------------------

fn plausible(p: usize) -> bool {
    p >= 0x1_0000 && p < 0x0000_8000_0000_0000 && (p & 7) == 0
}

fn readable(addr: usize, len: usize) -> bool {
    if addr < 0x1_0000 || len == 0 {
        return false;
    }
    let Some(end) = addr.checked_add(len) else {
        return false;
    };
    let Some(r) = sys::query(addr) else {
        return false;
    };
    r.readable() && end <= r.base.saturating_add(r.size)
}

fn sig_matches(rva: u32, sig: &[u8]) -> bool {
    let addr = game_addr(rva);
    if !readable(addr, sig.len()) {
        return false;
    }
    // SAFETY: verified committed and readable via `sys::query`.
    unsafe { core::slice::from_raw_parts(addr as *const u8, sig.len()) == sig }
}

fn vehicle_control_verified() -> bool {
    static STATE: AtomicU8 = AtomicU8::new(0);
    match STATE.load(Ordering::Relaxed) {
        1 => true,
        2 => false,
        _ => {
            let ok = sig_matches(GET_CTRL_RVA, GET_CTRL_SIG)
                && sig_matches(SET_CHAN_RVA, SET_CHAN_SIG);
            STATE.store(if ok { 1 } else { 2 }, Ordering::Relaxed);
            ok
        }
    }
}

fn landing_gear_verified() -> bool {
    static STATE: AtomicU8 = AtomicU8::new(0);
    match STATE.load(Ordering::Relaxed) {
        1 => true,
        2 => false,
        _ => {
            let ok = sig_matches(GET_LG_RVA, GET_LG_SIG);
            STATE.store(if ok { 1 } else { 2 }, Ordering::Relaxed);
            ok
        }
    }
}

fn transmission_verified() -> bool {
    static STATE: AtomicU8 = AtomicU8::new(0);
    match STATE.load(Ordering::Relaxed) {
        1 => true,
        2 => false,
        _ => {
            let ok = sig_matches(GET_TRANS_COMP_RVA, GET_TRANS_COMP_SIG)
                && sig_matches(SET_GEAR_CLAMP_RVA, SET_GEAR_CLAMP_SIG)
                && sig_matches(TRANS_UPDATE_ORIG_RVA, TRANS_UPDATE_ORIG_SIG);
            STATE.store(if ok { 1 } else { 2 }, Ordering::Relaxed);
            ok
        }
    }
}

fn engine_comp_verified() -> bool {
    static STATE: AtomicU8 = AtomicU8::new(0);
    match STATE.load(Ordering::Relaxed) {
        1 => true,
        2 => false,
        _ => {
            let ok = sig_matches(GET_ENG_COMP_RVA, GET_ENG_COMP_SIG);
            STATE.store(if ok { 1 } else { 2 }, Ordering::Relaxed);
            ok
        }
    }
}

/// Thread-safe raw control query (pad 0) usable from both `simulation_tick` and the 60 Hz
/// `CTransmission::Update` hook. Every `INPUT_*` command takes the game's own script/pad lock.
fn query_control_raw(cmd: &Command, control: Control) -> raw_cmd::Results {
    let mut a = CmdArgs::new();
    a.i32(0).u32(control.hash());
    // SAFETY: every control query takes `(i32 pad, u32 control)` and writes one result slot.
    unsafe { raw_cmd::call(cmd, &a, 1) }
}

fn ctrl_active_raw(c: Control) -> bool {
    query_control_raw(&g_layout::IS_CONTROL_PRESSED, c).bool()
        || query_control_raw(&g_layout::IS_CONTROL_JUST_PRESSED, c).bool()
        || query_control_raw(&g_layout::GET_CONTROL_NORMAL, c).f32() > 0.5
}

fn ctrl_value_raw(c: Control) -> f32 {
    query_control_raw(&g_layout::GET_CONTROL_NORMAL, c)
        .f32()
        .max(query_control_raw(&g_layout::GET_CONTROL_UNBOUND_NORMAL, c).f32())
        .clamp(0.0, 1.0)
}

/// Disables ONLY the exact control action (`also_related = false`) so `INPUT_FRONTEND_*`
/// controls bound to the same physical DualSense/Xbox button stay 100% enabled and readable!
fn disable_control_raw(c: Control) {
    let mut a = CmdArgs::new();
    a.i32(0).u32(c.hash()).bool(false);
    // SAFETY: `DISABLE_CONTROL_ACTION` is verified lock-protected (`0x144BC94F0` / `0x14198C8A0`).
    unsafe { raw_cmd::call(&g_layout::DISABLE_CONTROL_ACTION, &a, 0) };
}

/// Drive-by weapon controls (aim, fire, reload). While the driver holds a weapon and
/// `Auto-Clutch While Armed` is on, these are never suppressed: only clutch input is ignored.
fn is_drive_by_weapon_control(c: Control) -> bool {
    let h = c.hash();
    h == CTRL_VEH_ATTACK.hash()
        || h == CTRL_VEH_ATTACK2.hash()
        || h == CTRL_VEH_AIM.hash()
        || h == CTRL_VEH_GUN_TRIGGER.hash()
        || h == CTRL_VEH_PASSENGER_ATTACK.hash()
        || h == CTRL_RELOAD.hash()
}

/// Vehicle-menu / radio / light controls that live on the D-pad. They are never suppressed while
/// D-pad Left or Right is physically held, so holding D-pad Left always opens the vehicle menu.
fn is_dpad_lr_vehicle_control(c: Control) -> bool {
    let h = c.hash();
    h == CTRL_VEH_HEADLIGHT.hash()
        || h == CTRL_VEH_ROOF.hash()
        || h == CTRL_VEH_NEXT_RADIO.hash()
        || h == CTRL_VEH_PREV_RADIO.hash()
        || h == CTRL_VEH_RADIO_WHEEL.hash()
}

/// Context for the 60 Hz conflict suppressor.
#[derive(Clone, Copy, Default)]
struct SuppressCtx {
    /// Clutch input is blocked while armed (see [`armed_clutch_block`]): keep drive-by controls live.
    armed: bool,
    /// D-pad Left or Right is physically held: keep the vehicle menu / radio / lights live.
    dpad_lr_held: bool,
}

/// Pure filter: whether `c` may be disabled under `ctx`.
fn may_suppress(ctx: SuppressCtx, c: Control) -> bool {
    !(ctx.armed && is_drive_by_weapon_control(c)) && !(ctx.dpad_lr_held && is_dpad_lr_vehicle_control(c))
}

fn suppress_raw(ctx: SuppressCtx, c: Control) {
    if may_suppress(ctx, c) {
        disable_control_raw(c);
    }
}

fn disable_in_car_melee_raw(ctx: SuppressCtx) {
    suppress_raw(ctx, CTRL_VEH_MELEE_HOLD);
    suppress_raw(ctx, CTRL_VEH_MELEE_LEFT);
    suppress_raw(ctx, CTRL_VEH_MELEE_RIGHT);
    suppress_raw(ctx, CTRL_VEH_PASSENGER_ATTACK);
    suppress_raw(ctx, CTRL_MELEE_ATTACK);
    suppress_raw(ctx, CTRL_MELEE_ATTACK_LIGHT);
    suppress_raw(ctx, CTRL_MELEE_ATTACK_HEAVY);
    suppress_raw(ctx, CTRL_MELEE_ATTACK_ALTERNATE);
}

/// Lights / radio conflicts of the shift buttons. `INPUT_VEH_OPEN_VEHICLE_MENU` (hold D-pad Left)
/// is deliberately NOT in this list (v0.4.0): no preset uses D-pad Left, and disabling it from the
/// physics thread made the vehicle menu open only some of the time.
fn disable_veh_light_and_radio_conflicts_raw(ctx: SuppressCtx) {
    suppress_raw(ctx, CTRL_VEH_HEADLIGHT);
    suppress_raw(ctx, CTRL_VEH_ROOF);
    suppress_raw(ctx, CTRL_VEH_NEXT_RADIO);
    suppress_raw(ctx, CTRL_VEH_PREV_RADIO);
}

/// v0.4.15: polls the range / splitter pad buttons (presses are queued for
/// `simulation_tick`) and blocks the game's own action of a bound D-pad button while it is held
/// and just after (Right / Down: radio, lights, the HUD action). D-pad Left is never blocked and
/// fires on the release of a short tap, so holding it still opens the vehicle menu.
fn poll_range_split_raw(now_ms: u64, auto_mode: bool, preset: ControllerPreset, buttons: u16) {
    // v0.4.19: with a mode-cycle button set, the pad is read with the feature off too.
    let cycle_pad = range::RS_CYCLE_PAD.load(Ordering::Relaxed) != range::PadButton::Off as u8;
    // v0.4.19: also the game's own pad devices (what its update read: any runtime's pad, a
    // DualSense the runtime presents as a pad), as the mod menus read them; XInput alone missed
    // D-pad taps on some setups.
    let buttons = buttons | pad::read_game_devices().map_or(0, |p| p.buttons);
    if !cycle_pad && (auto_mode || range::RS_MODE.load(Ordering::Relaxed) == 0) {
        range::poll(now_ms, false, auto_mode, false, 0, false, false, false);
        return;
    }
    let sup = range::poll(
        now_ms,
        false,
        auto_mode,
        preset == ControllerPreset::DpadUpDown,
        buttons,
        ctrl_active_raw(CTRL_FRONTEND_LEFT),
        ctrl_active_raw(CTRL_FRONTEND_RIGHT),
        ctrl_active_raw(CTRL_FRONTEND_DOWN),
    );
    // Same lists as the D-pad shift preset; never the vehicle menu (D-pad Left is never blocked).
    if sup.right || sup.down {
        disable_control_raw(CTRL_VEH_HEADLIGHT);
        disable_control_raw(CTRL_VEH_ROOF);
        disable_control_raw(CTRL_VEH_NEXT_RADIO);
        disable_control_raw(CTRL_VEH_PREV_RADIO);
    }
    if sup.down {
        disable_control_raw(CTRL_HUD_SPECIAL);
        disable_control_raw(CTRL_VEH_RADIO_WHEEL);
    }
}

/// While armed, the LB/RB shift preset sits on the drive-by aim/fire buttons, so it pauses
/// (no shifting, no suppression) until the weapon is put away. Other presets keep shifting.
fn effective_controller_preset(preset: ControllerPreset, armed_override: bool) -> ControllerPreset {
    if armed_override && preset == ControllerPreset::LbRb {
        ControllerPreset::Off
    } else {
        preset
    }
}

/// Suppresses conflicting in-vehicle gameplay controls using `also_related = false` so
/// `INPUT_FRONTEND_*` stays 100% readable on native DualSense controllers while blocking
/// headlights, melee, cinematic cam, weapon switch, duck, and attacks on 100% of frames.
/// Drive-by weapon controls stay live while armed (`ctx.armed`), and D-pad Left/Right controls stay
/// live while that D-pad direction is held (`ctx.dpad_lr_held`).
fn suppress_controller_conflicts_raw(
    preset: ControllerPreset,
    suppress_up: bool,
    suppress_down: bool,
    clutch: ControllerClutch,
    ctx: SuppressCtx,
) {
    let d = |c: Control| suppress_raw(ctx, c);
    match preset {
        ControllerPreset::Off => {}
        ControllerPreset::CircleSquare => {
            if suppress_up {
                d(CTRL_VEH_CIN_CAM);
                d(CTRL_VEH_ATTACK);
                d(CTRL_VEH_ATTACK2);
                d(CTRL_VEH_SHUFFLE);
                d(CTRL_RELOAD);
                disable_veh_light_and_radio_conflicts_raw(ctx);
                disable_in_car_melee_raw(ctx);
            }
            if suppress_down {
                d(CTRL_VEH_SELECT_NEXT_WEAPON);
                d(CTRL_VEH_SELECT_PREV_WEAPON);
                d(CTRL_VEH_DUCK);
                d(CTRL_VEH_ATTACK);
                d(CTRL_VEH_ATTACK2);
                d(CTRL_JUMP);
                disable_veh_light_and_radio_conflicts_raw(ctx);
                disable_in_car_melee_raw(ctx);
            }
        }
        ControllerPreset::LbRb => {
            if suppress_up {
                d(CTRL_VEH_HANDBRAKE);
                d(CTRL_VEH_DUCK);
                d(CTRL_VEH_ATTACK);
                d(CTRL_VEH_ATTACK2);
                d(CTRL_VEH_PASSENGER_ATTACK);
                d(CTRL_VEH_GUN_TRIGGER);
                disable_veh_light_and_radio_conflicts_raw(ctx);
                disable_in_car_melee_raw(ctx);
            }
            if suppress_down {
                d(CTRL_VEH_AIM);
                d(CTRL_VEH_DUCK);
                d(CTRL_VEH_ATTACK);
                d(CTRL_VEH_ATTACK2);
                d(CTRL_VEH_PASSENGER_ATTACK);
                d(CTRL_VEH_GUN_TRIGGER);
                disable_veh_light_and_radio_conflicts_raw(ctx);
                disable_in_car_melee_raw(ctx);
            }
        }
        ControllerPreset::DpadUpDown => {
            if suppress_up {
                d(CTRL_PHONE);
                d(CTRL_VEH_RADIO_WHEEL);
                disable_veh_light_and_radio_conflicts_raw(ctx);
                disable_in_car_melee_raw(ctx);
            }
            if suppress_down {
                d(CTRL_HUD_SPECIAL);
                d(CTRL_VEH_RADIO_WHEEL);
                disable_veh_light_and_radio_conflicts_raw(ctx);
                disable_in_car_melee_raw(ctx);
            }
        }
    }

    match clutch {
        ControllerClutch::Off => {}
        ControllerClutch::LbL1 => {
            d(CTRL_VEH_AIM);
            d(CTRL_VEH_ATTACK);
            d(CTRL_VEH_GUN_TRIGGER);
            d(CTRL_VEH_MELEE_LEFT);
            d(CTRL_VEH_MELEE_HOLD);
        }
        ControllerClutch::RbR1 => {
            d(CTRL_VEH_HANDBRAKE);
            d(CTRL_VEH_ATTACK2);
            d(CTRL_VEH_MELEE_RIGHT);
            d(CTRL_VEH_MELEE_HOLD);
        }
    }
}

fn reset_launch_bite_atomics() {
    HOOK_LAUNCH_START_MS.store(0, Ordering::Relaxed);
    HOOK_LAUNCH_UNTIL_MS.store(0, Ordering::Release);
    HOOK_LAUNCH_REV_RATIO_BITS.store(0, Ordering::Relaxed);
    HOOK_LAUNCH_DIR.store(0, Ordering::Relaxed);
    HOOK_LAST_REV_RATIO_BITS.store(0, Ordering::Relaxed);
    HOOK_LAST_REV_MS.store(0, Ordering::Relaxed);
    HOOK_BURNOUT_ACTIVE.store(false, Ordering::Release);
    HOOK_BURNOUT_REV_RATIO_BITS.store(0, Ordering::Relaxed);
    HOOK_CREEP_ACTIVE.store(false, Ordering::Release);
}

fn publish_launch_bite_atomics(now_ms: u64, duration_ms: u64, rev_ratio: f32, dir: i32) {
    HOOK_LAUNCH_START_MS.store(now_ms, Ordering::Relaxed);
    HOOK_LAUNCH_REV_RATIO_BITS.store(rev_ratio.clamp(0.0, 1.0).to_bits(), Ordering::Relaxed);
    HOOK_LAUNCH_DIR.store(dir, Ordering::Relaxed);
    HOOK_LAUNCH_UNTIL_MS.store(now_ms.saturating_add(duration_ms), Ordering::Release);
}

fn reset_physics_ctrl_state() {
    HOOK_CTRL_POLL_LAST_MS.store(0, Ordering::Relaxed);
    HOOK_CTRL_PREV_UP.store(false, Ordering::Relaxed);
    HOOK_CTRL_PREV_DOWN.store(false, Ordering::Relaxed);
    HOOK_CTRL_UP_SINCE.store(0, Ordering::Relaxed);
    HOOK_CTRL_DOWN_SINCE.store(0, Ordering::Relaxed);
    HOOK_LAST_CTRL_SHIFT_MS.store(0, Ordering::Relaxed);
    HOOK_PENDING_SHIFT_DELTA.store(0, Ordering::Relaxed);
    HOOK_CTRL_CLUTCH_HELD.store(false, Ordering::Relaxed);
    HOOK_ANY_CLUTCH_HELD.store(false, Ordering::Relaxed);
    HOOK_EXT_CLUTCH_BITS.store(0, Ordering::Relaxed);
    HOOK_EXT_CLUTCH_MS.store(0, Ordering::Relaxed);
    HOOK_DRIVER_ARMED.store(false, Ordering::Relaxed);
    HOOK_ARMED_UNTIL_MS.store(0, Ordering::Relaxed);
    HOOK_AIM_INTENT.store(false, Ordering::Relaxed);
    HOOK_AIM_UNTIL_MS.store(0, Ordering::Relaxed);
    HOOK_CLUTCH_PRESS_IGNORED.store(false, Ordering::Relaxed);
    HOOK_SHIFT_CUT_UNTIL_MS.store(0, Ordering::Relaxed);
    HOOK_CLUTCH_LATCH_UNTIL_MS.store(0, Ordering::Relaxed);
    HOOK_STALLED.store(false, Ordering::Relaxed);
    HOOK_ENGINE_OFF.store(false, Ordering::Relaxed);
    HOOK_AIRBORNE.store(false, Ordering::Relaxed);
    HOOK_FWD_SPEED_BITS.store(0, Ordering::Relaxed);
    HOOK_FWD_Z_BITS.store(0, Ordering::Relaxed);
    HOOK_LAST_THROTTLE_IN_BITS.store(0, Ordering::Relaxed);
    HOOK_LAST_BRAKE_IN_BITS.store(0, Ordering::Relaxed);
    HOOK_LAST_HANDBRAKE.store(false, Ordering::Relaxed);
    reset_live_hud_atomics();
}

fn reset_live_hud_atomics() {
    HOOK_LIVE_RPM_NORM_BITS.store(0, Ordering::Relaxed);
    HOOK_LIVE_RPM_BITS.store(0, Ordering::Relaxed);
    HOOK_LIVE_SPEED_MPS_BITS.store(0, Ordering::Relaxed);
    HOOK_LIVE_RPM_MS.store(0, Ordering::Relaxed);
    HOOK_LIVE_RPM_SEQ.store(0, Ordering::Release);
    HOOK_SMOOTH_RPM_BITS.store(0, Ordering::Relaxed);
    HOOK_SMOOTH_LAST_MS.store(0, Ordering::Relaxed);
    HOOK_HUD_PUSH_LAST_MS.store(0, Ordering::Relaxed);
    HOOK_HUD_RESET_SMOOTH.store(true, Ordering::Release);
    HOOK_TRANS_IDLE_OMEGA_BITS.store(0, Ordering::Relaxed);
    HOOK_TRANS_MAX_OMEGA_BITS.store(0, Ordering::Relaxed);
    HOOK_OBSERVED_PEAK_OMEGA_BITS.store(0, Ordering::Relaxed);
}

/// Pure `#![no_std]` approximation of `e^(-x)` for `x >= 0.0` (max error `< 1e-6`, strictly
/// monotone decreasing in `(0, 1]`, never NaN) using `[2/2]` Padé after `64x` range reduction.
fn exp_neg_f32(x: f32) -> f32 {
    if !x.is_finite() {
        return 0.0;
    }
    if x <= 0.0 {
        return 1.0;
    }
    if x >= 20.0 {
        return 0.0;
    }
    let y = x * (1.0 / 64.0);
    let y2 = y * y;
    let num = 1.0 - 0.5 * y + (1.0 / 12.0) * y2;
    let den = 1.0 + 0.5 * y + (1.0 / 12.0) * y2;
    let mut r = (num / den).clamp(0.0, 1.0);
    // Square 6 times: r^(2^6) = r^64 = e^(-x).
    for _ in 0..6 {
        r *= r;
    }
    r.clamp(0.0, 1.0)
}

/// Frame-rate-independent exponential smoothing for the 60 Hz HUD tachometer:
/// - Fast attack (`TACH_SMOOTH_ATTACK_K = 28.0`) on rev-up for crisp throttle response
/// - Smooth decay (`TACH_SMOOTH_DECAY_K = 16.0`) on rev-down for fluid needle drop
/// - Clean snap when `reset` is true or `dt_sec >= TACH_SMOOTH_SNAP_DT` (e.g. vehicle switch)
/// - Strictly clamped to `0.0..=1.0` with zero NaN or overshoot
fn step_tach_smooth(current: f32, target: f32, dt_sec: f32, reset: bool) -> f32 {
    let tgt = if target.is_finite() {
        target.clamp(0.0, 1.0)
    } else {
        0.0
    };
    if reset || !current.is_finite() || !dt_sec.is_finite() || dt_sec >= TACH_SMOOTH_SNAP_DT {
        return tgt;
    }
    let cur = current.clamp(0.0, 1.0);
    if dt_sec <= 0.0 {
        return cur;
    }
    let k = if tgt >= cur {
        TACH_SMOOTH_ATTACK_K
    } else {
        TACH_SMOOTH_DECAY_K
    };
    let alpha = (1.0 - exp_neg_f32(dt_sec * k)).clamp(0.0, 1.0);
    (cur + (tgt - cur) * alpha).clamp(0.0, 1.0)
}

/// Publishes live 60 Hz `CEngine` RPM and vehicle speed from `hooked_transmission_update` into
/// shared atomics and pushes a silky-smooth 60 Hz `root.setLive(...)` update to the Scaleform HUD
/// (using a non-blocking try-lock so physics can never stall on home-thread HUD lifecycle calls).
unsafe fn publish_live_hud_from_physics(now_ms: u64, trans_idle_omega: f32, trans_max_omega: f32) {
    let stalled = HOOK_STALLED.load(Ordering::Relaxed);
    let engine_off = HOOK_ENGINE_OFF.load(Ordering::Relaxed);

    let (rpm_norm, rpm_val) = if stalled || engine_off {
        (0.0f32, 0.0f32)
    } else {
        let c_eng = HOOK_CENGINE_PTR.load(Ordering::Acquire);
        if !plausible(c_eng) {
            return;
        }
        let cur_omega = engine::rd::<f32>(c_eng + CENGINE_OMEGA_OFF);
        let eng_max = engine::rd::<f32>(c_eng + CENGINE_MAX_OMEGA_OFF);
        let eng_idle = engine::rd::<f32>(c_eng + CENGINE_IDLE_OMEGA_OFF);
        let prev_peak = f32::from_bits(HOOK_OBSERVED_PEAK_OMEGA_BITS.load(Ordering::Relaxed));
        let Some((norm, rpm, _redline_rpm, next_peak)) = compute_tach_telemetry(
            cur_omega,
            eng_idle,
            eng_max,
            trans_idle_omega,
            trans_max_omega,
            prev_peak,
        ) else {
            return;
        };
        if next_peak > prev_peak {
            HOOK_OBSERVED_PEAK_OMEGA_BITS.store(next_peak.to_bits(), Ordering::Relaxed);
        }
        (norm, rpm)
    };

    let (fwd_speed, _) = read_live_veh_motion();
    let speed_mps = if fwd_speed.is_finite() {
        fwd_speed.abs()
    } else {
        0.0
    };

    HOOK_LIVE_RPM_NORM_BITS.store(rpm_norm.to_bits(), Ordering::Relaxed);
    HOOK_LIVE_RPM_BITS.store(rpm_val.to_bits(), Ordering::Relaxed);
    HOOK_LIVE_SPEED_MPS_BITS.store(speed_mps.to_bits(), Ordering::Relaxed);
    HOOK_LIVE_RPM_MS.store(now_ms, Ordering::Relaxed);
    HOOK_LIVE_RPM_SEQ.fetch_add(1, Ordering::Release);

    // Step frame-rate-independent exponential smoothing at 60 Hz.
    let reset = HOOK_HUD_RESET_SMOOTH.swap(false, Ordering::AcqRel);
    let prev_smooth = f32::from_bits(HOOK_SMOOTH_RPM_BITS.load(Ordering::Relaxed));
    let prev_ms = HOOK_SMOOTH_LAST_MS.swap(now_ms, Ordering::AcqRel);
    let dt_sec = if prev_ms == 0 || reset {
        TACH_SMOOTH_SNAP_DT
    } else {
        now_ms.saturating_sub(prev_ms) as f32 / 1000.0
    };
    let smooth_norm = step_tach_smooth(prev_smooth, rpm_norm, dt_sec, reset);
    HOOK_SMOOTH_RPM_BITS.store(smooth_norm.to_bits(), Ordering::Relaxed);

    if !HOOK_HUD_VISIBLE.load(Ordering::Acquire) {
        return;
    }
    let last_push = HOOK_HUD_PUSH_LAST_MS.load(Ordering::Relaxed);
    if now_ms.saturating_sub(last_push) < HUD_LIVE_PUSH_MIN_MS {
        return;
    }
    if HOOK_HUD_PUSH_LAST_MS
        .compare_exchange(last_push, now_ms, Ordering::AcqRel, Ordering::Relaxed)
        .is_err()
    {
        return;
    }

    // v0.4.1: Automatic mode shows the selector (P R N D 2 1), not the box's current gear, so the
    // 60 Hz push no longer overwrites `D` with 1-2-3-4 (it looked like the selector ran by itself).
    let mut label_buf = [0u8; 4];
    let gear_str = if HOOK_AUTO_MODE.load(Ordering::Relaxed) {
        AutoSel::from_u8(HOOK_AUTO_SEL.load(Ordering::Relaxed)).label()
    } else {
        // v0.4.15: "L3" / "H5" / "4+" with the range box / splitter on (plain gears otherwise).
        range::gear_label_into(
            &mut label_buf,
            HOOK_LOGICAL_GEAR.load(Ordering::Relaxed).clamp(-1, 8) as i8,
            range::RS_MODE.load(Ordering::Relaxed),
            range::RS_HIGH.load(Ordering::Relaxed),
            range::RS_SPLIT_HIGH.load(Ordering::Relaxed),
        )
    };
    let rpm_int = (((rpm_val.max(0.0) + 25.0) as i32) / 50) * 50;
    let units = SpeedUnits::from_i64(HOOK_HUD_SPEED_UNITS.load(Ordering::Relaxed) as i64);
    let spd_int = units.convert_mps(speed_mps);

    let _ = try_with_hud_movie(|slot| {
        if let Some(mv) = slot.as_ref() {
            if mv.ready() && mv.on_screen() {
                let _ = mv.call(
                    "root.setLive",
                    &[
                        MovieArg::Str(gear_str),
                        MovieArg::Num(smooth_norm as f64),
                        MovieArg::Int(rpm_int),
                        MovieArg::Int(spd_int),
                    ],
                );
            }
        }
    });
}

#[derive(Clone, Copy)]
struct PhysicsInputSnapshot {
    mode: u8,
    throttle_in: f32,
    brake_in: f32,
    handbrake: bool,
}

fn read_live_veh_motion() -> (f32, f32) {
    let veh_ptr = TARGET_VEH_PTR.load(Ordering::Acquire);
    let veh_slot = TARGET_VEH_SLOT.load(Ordering::Relaxed);
    if plausible(veh_ptr) && engine::Pool::Vehicles.slot_of(veh_ptr) == Some(veh_slot) {
        // SAFETY: `veh_ptr` is verified live in `Pool::Vehicles` at the matching slot.
        unsafe {
            if let Some(vel) = engine::velocity(veh_ptr) {
                let basis = engine::basis(veh_ptr);
                let fwd = basis[1];
                let fwd_speed = vel.x * fwd.x + vel.y * fwd.y + vel.z * fwd.z;
                if fwd_speed.is_finite() && fwd.z.is_finite() {
                    return (fwd_speed, fwd.z);
                }
            }
        }
    }
    let fallback_speed = f32::from_bits(HOOK_FWD_SPEED_BITS.load(Ordering::Relaxed));
    let fallback_z = f32::from_bits(HOOK_FWD_Z_BITS.load(Ordering::Relaxed));
    (
        if fallback_speed.is_finite() { fallback_speed } else { 0.0 },
        if fallback_z.is_finite() { fallback_z } else { 0.0 },
    )
}

/// 60 Hz physics-thread controller/keyboard poller, conflict suppressor, and instant
/// clutch-engagement evaluator (throttled to once per >= 12 ms).
///
/// Why this runs here instead of only in `simulation_tick`:
/// - VIper's home-thread `ThreadGate` runs `simulation_tick` at ~4 Hz (~200-350 ms between ticks),
///   which missed short controller taps (< 150 ms) on native DualSense, let `DISABLE_CONTROL_ACTION`
///   expire, AND left `HOOK_MODE_DISENGAGED` / `KEY_THROTTLE = 0.0` active for up to 250 ms after
///   releasing the clutch or shifting `N -> 1st/R`!
/// - Polling both controller and keyboard clutch/throttle/brake at 60 Hz catches every shift tap,
///   clutch drop, and burnout brake-release on frame 0 (< 16 ms) with zero hesitation!
fn poll_controls_from_physics(now_ms: u64, mut mode: u8) -> PhysicsInputSnapshot {
    let cached_snapshot = |m: u8| PhysicsInputSnapshot {
        mode: m,
        throttle_in: f32::from_bits(HOOK_LAST_THROTTLE_IN_BITS.load(Ordering::Relaxed)).clamp(0.0, 1.0),
        brake_in: f32::from_bits(HOOK_LAST_BRAKE_IN_BITS.load(Ordering::Relaxed)).clamp(0.0, 1.0),
        handbrake: HOOK_LAST_HANDBRAKE.load(Ordering::Relaxed),
    };

    let auto_clutch_armed = HOOK_AUTO_CLUTCH_ARMED.load(Ordering::Relaxed);
    let driver_armed = driver_armed_now(now_ms);
    let armed_override = is_armed_auto_clutch_override(auto_clutch_armed, driver_armed);

    let last = HOOK_CTRL_POLL_LAST_MS.load(Ordering::Relaxed);
    if now_ms.saturating_sub(last) < PHYSICS_CTRL_POLL_MIN_MS {
        if !armed_override && HOOK_ANY_CLUTCH_HELD.load(Ordering::Relaxed) {
            return cached_snapshot(HOOK_MODE_DISENGAGED);
        }
        return cached_snapshot(mode);
    }
    if HOOK_CTRL_POLL_LAST_MS
        .compare_exchange(last, now_ms, Ordering::AcqRel, Ordering::Relaxed)
        .is_err()
    {
        if !armed_override && HOOK_ANY_CLUTCH_HELD.load(Ordering::Relaxed) {
            return cached_snapshot(HOOK_MODE_DISENGAGED);
        }
        return cached_snapshot(mode);
    }

    // Never interfere with controller or keyboard navigation while any VIper mod menu is open.
    if bus::any_menu_blocking(now_ms) {
        range::poll(now_ms, true, false, false, 0, false, false, false);
        HOOK_CTRL_PREV_UP.store(false, Ordering::Relaxed);
        HOOK_CTRL_PREV_DOWN.store(false, Ordering::Relaxed);
        HOOK_CTRL_UP_SINCE.store(0, Ordering::Relaxed);
        HOOK_CTRL_DOWN_SINCE.store(0, Ordering::Relaxed);
        HOOK_CTRL_CLUTCH_HELD.store(false, Ordering::Relaxed);
        HOOK_ANY_CLUTCH_HELD.store(false, Ordering::Relaxed);
        HOOK_AIM_INTENT.store(false, Ordering::Relaxed);
        HOOK_LAST_THROTTLE_IN_BITS.store(0f32.to_bits(), Ordering::Relaxed);
        HOOK_LAST_BRAKE_IN_BITS.store(0f32.to_bits(), Ordering::Relaxed);
        HOOK_LAST_HANDBRAKE.store(false, Ordering::Relaxed);
        return PhysicsInputSnapshot {
            mode,
            throttle_in: 0.0,
            brake_in: 0.0,
            handbrake: false,
        };
    }

    // v0.4.1: held drive-by aim counts as armed at 60 Hz (the game's armed check only runs on the
    // ~4 Hz home thread), unless LB/L1 is itself the clutch or shift-down button.
    let auto_mode = HOOK_AUTO_MODE.load(Ordering::Relaxed);
    let cfg_preset = ControllerPreset::from_i64(HOOK_CTRL_PRESET.load(Ordering::Relaxed) as i64);
    let cfg_clutch = if auto_mode {
        // No clutch pedal in Automatic mode: the clutch button keeps its normal game function.
        ControllerClutch::Off
    } else {
        ControllerClutch::from_i64(HOOK_CTRL_CLUTCH.load(Ordering::Relaxed) as i64)
    };
    // v0.4.2: L1/LB aim read from every source (both in-vehicle aim actions, the frontend L1
    // action and the raw pad), so a native DualSense without the Keyboard & Mouse mod counts too.
    let kb = read_game_keyboard();
    let pad_state = pad::read_game_pad(now_ms);
    let aim_held = aim_counts_as_armed(cfg_preset, cfg_clutch)
        && aim_input_held(
            ctrl_active_raw(CTRL_VEH_AIM),
            ctrl_active_raw(CTRL_VEH_PASSENGER_AIM),
            // v0.4.5: the L1 hold reads as `INPUT_OPEN_VEHICLE_TRUNK_MENU` for its whole length,
            // while `INPUT_VEH_AIM` and `INPUT_FRONTEND_LB` drop out about a second into it.
            ctrl_active_raw(CTRL_FRONTEND_LB) || ctrl_active_raw(CTRL_OPEN_TRUNK_MENU),
            pad_state.buttons,
        );
    let mut aim_until = HOOK_AIM_UNTIL_MS.load(Ordering::Relaxed);
    // v0.4.6: aim counts as armed whatever `Auto-Clutch While Armed` says, because R1/L1 as the
    // clutch are blocked while armed either way (see [`armed_clutch_block`]).
    let aim_intent = step_aim_grace(aim_held, now_ms, &mut aim_until);
    HOOK_AIM_UNTIL_MS.store(aim_until, Ordering::Relaxed);
    HOOK_AIM_INTENT.store(aim_intent, Ordering::Release);
    let driver_armed = driver_armed || aim_intent;
    let armed_block = !auto_mode && armed_clutch_block(auto_clutch_armed, cfg_clutch, driver_armed);
    let pad_lt = pad_state.left_trigger as f32 / 255.0;
    let pad_rt = pad_state.right_trigger as f32 / 255.0;

    let rt_vals = THROTTLE_CONTROLS.map(ctrl_value_raw);
    let rt_ctrl = game_throttle_value(|c| {
        THROTTLE_CONTROLS.iter().position(|x| x.hash() == c.hash()).map_or(0.0, |i| rt_vals[i])
    });
    let w_down = kb.is_down(Key::W);
    let throttle_in = resolve_free_rev_throttle(rt_ctrl, w_down, pad_rt);
    let brake_in = ctrl_value_raw(CTRL_VEH_BRAKE)
        .max(ctrl_value_raw(CTRL_FRONTEND_LT))
        .clamp(0.0, 1.0)
        .max(pad_lt);
    let handbrake = ctrl_active_raw(CTRL_VEH_HANDBRAKE);

    HOOK_LAST_THROTTLE_IN_BITS.store(throttle_in.to_bits(), Ordering::Relaxed);
    HOOK_LAST_BRAKE_IN_BITS.store(brake_in.to_bits(), Ordering::Relaxed);
    HOOK_LAST_HANDBRAKE.store(handbrake, Ordering::Relaxed);

    let preset = effective_controller_preset(cfg_preset, armed_block);
    let suppress_ctx = SuppressCtx {
        armed: armed_block,
        dpad_lr_held: (pad_state.buttons & (XINPUT_DPAD_LEFT | XINPUT_DPAD_RIGHT)) != 0
            || ctrl_active_raw(CTRL_FRONTEND_LEFT)
            || ctrl_active_raw(CTRL_FRONTEND_RIGHT),
    };
    // Effective clutch button for suppression: `Off` while armed (drive-by controls stay live).
    let clutch_cfg = effective_controller_clutch(cfg_clutch, armed_block);

    // Read NEVER-DISABLED `INPUT_FRONTEND_*` controls so native DualSense works at 60 Hz with 0 ms delay.
    let (game_up, game_down) = match preset {
        ControllerPreset::Off => (false, false),
        ControllerPreset::CircleSquare => (
            ctrl_active_raw(CTRL_FRONTEND_CANCEL),
            ctrl_active_raw(CTRL_FRONTEND_X),
        ),
        ControllerPreset::LbRb => (
            ctrl_active_raw(CTRL_FRONTEND_RB),
            ctrl_active_raw(CTRL_FRONTEND_LB),
        ),
        ControllerPreset::DpadUpDown => (
            ctrl_active_raw(CTRL_FRONTEND_UP),
            ctrl_active_raw(CTRL_FRONTEND_DOWN),
        ),
    };
    let (ctrl_up_now, ctrl_down_now) =
        resolve_controller_shift_inputs(preset, pad_state.buttons, game_up, game_down);

    // Read the configured clutch button even while armed so the press gate below can see a press
    // that started armed and keep ignoring it until release.
    let game_clutch = game_clutch_down_raw(cfg_clutch);
    let raw_ctrl_clutch_down =
        resolve_controller_clutch_input(cfg_clutch, pad_state.buttons, game_clutch);

    // Evaluate BOTH controller clutch AND keyboard clutch (LShift/RShift in Manual Clutch +
    // custom bound clutch keys + tap-to-clutch latch) at 60 Hz so releasing ANY clutch engages
    // on frame 0 (< 16 ms) instead of waiting up to 250 ms for `simulation_tick`!
    // When `armed_override` is active (driver holding a weapon + Auto-Clutch While Armed On),
    // treat clutch mode as Auto and ignore all manual clutch inputs so RB/R1 / LB/L1 drive-by
    // shooting never disengages the drivetrain!
    let configured_mode = if HOOK_MANUAL_CLUTCH.load(Ordering::Relaxed) {
        ClutchMode::Manual
    } else {
        ClutchMode::Auto
    };
    let clutch_mode = effective_clutch_mode(configured_mode, auto_clutch_armed, driver_armed);
    let manual_clutch = clutch_mode == ClutchMode::Manual;
    let shift_down = State::is_shift_down(&kb);
    let bk0 = HOOK_BOUND_CLUTCH_KEY0.load(Ordering::Relaxed) as usize;
    let bk1 = HOOK_BOUND_CLUTCH_KEY1.load(Ordering::Relaxed) as usize;
    let bound_clutch_down = (bk0 != 0 && (kb.0[bk0] & g_layout::KEY_DOWN) != 0)
        || (bk1 != 0 && (kb.0[bk1] & g_layout::KEY_DOWN) != 0);
    let clutch_latch_until = HOOK_CLUTCH_LATCH_UNTIL_MS.load(Ordering::Relaxed);

    // v0.4.1 press gate: any clutch input (pad button, Shift in Manual Clutch, bound clutch key)
    // held while armed is ignored until it is released.
    let raw_any_clutch = !auto_mode
        && (raw_ctrl_clutch_down
            || bound_clutch_down
            || (configured_mode == ClutchMode::Manual && shift_down));
    let mut press_ignored = HOOK_CLUTCH_PRESS_IGNORED.load(Ordering::Relaxed);
    let clutch_allowed = step_armed_clutch_gate(armed_block, raw_any_clutch, &mut press_ignored);
    HOOK_CLUTCH_PRESS_IGNORED.store(press_ignored, Ordering::Release);
    if raw_any_clutch && !HOOK_CLUTCH_TRACE_PREV_DOWN.load(Ordering::Relaxed) {
        let shift_clutch = configured_mode == ClutchMode::Manual && shift_down;
        let bits = clutch_trace_bits(&[
            (pad_state.buttons & clutch_pad_bit(cfg_clutch)) != 0,
            game_clutch,
            ctrl_active_raw(CTRL_VEH_HANDBRAKE),
            ctrl_active_raw(CTRL_VEH_ATTACK),
            aim_held,
            HOOK_DRIVER_ARMED.load(Ordering::Acquire),
            now_ms < HOOK_ARMED_UNTIL_MS.load(Ordering::Acquire),
            aim_intent,
            driver_armed,
            clutch_is_weapon_button(cfg_clutch),
            armed_block,
            clutch_allowed,
            auto_clutch_armed,
            bound_clutch_down || shift_clutch,
            shift_clutch,
            bound_clutch_down,
        ]);
        HOOK_CLUTCH_TRACE_BITS.store(bits, Ordering::Release);
        HOOK_CLUTCH_TRACE_SEQ.fetch_add(1, Ordering::AcqRel);
    }
    HOOK_CLUTCH_TRACE_PREV_DOWN.store(raw_any_clutch, Ordering::Relaxed);
    let ctrl_clutch_down = clutch_allowed && !armed_block && raw_ctrl_clutch_down;
    HOOK_CTRL_CLUTCH_HELD.store(ctrl_clutch_down, Ordering::Release);

    let ext_pedal = if auto_mode { 0.0 } else { ext_clutch_pedal_now(now_ms) };
    let ext_clutch_disengaged = ext_pedal >= EXT_CLUTCH_DISENGAGE_THRESHOLD;
    let ext_clutch_can_shift = ext_pedal >= EXT_CLUTCH_SHIFT_THRESHOLD;
    let clutch_held_now = !auto_mode
        && (ext_clutch_disengaged
            || (clutch_allowed
                && is_clutch_engaged_state_with_override(
                    clutch_mode,
                    armed_block,
                    now_ms,
                    clutch_latch_until,
                    shift_down,
                    bound_clutch_down,
                    ctrl_clutch_down,
                )));
    HOOK_ANY_CLUTCH_HELD.store(clutch_held_now, Ordering::Release);

    let mut prev_up = HOOK_CTRL_PREV_UP.load(Ordering::Relaxed);
    let mut up_since = HOOK_CTRL_UP_SINCE.load(Ordering::Relaxed);
    let mut prev_down = HOOK_CTRL_PREV_DOWN.load(Ordering::Relaxed);
    let mut down_since = HOOK_CTRL_DOWN_SINCE.load(Ordering::Relaxed);
    let last_shift = HOOK_LAST_CTRL_SHIFT_MS.load(Ordering::Relaxed);

    let (up_edge, suppress_up) = step_controller_shift_button(
        ctrl_up_now,
        &mut prev_up,
        &mut up_since,
        now_ms,
        false,
        last_shift,
    );
    let (down_edge, suppress_down) = step_controller_shift_button(
        ctrl_down_now,
        &mut prev_down,
        &mut down_since,
        now_ms,
        false,
        last_shift,
    );

    HOOK_CTRL_PREV_UP.store(prev_up, Ordering::Relaxed);
    HOOK_CTRL_UP_SINCE.store(up_since, Ordering::Relaxed);
    HOOK_CTRL_PREV_DOWN.store(prev_down, Ordering::Relaxed);
    HOOK_CTRL_DOWN_SINCE.store(down_since, Ordering::Relaxed);

    // Continuously suppress conflicting in-vehicle actions at 60 Hz (`also_related = false`).
    suppress_controller_conflicts_raw(preset, suppress_up, suppress_down, clutch_cfg, suppress_ctx);

    // v0.4.15: range box / splitter keys and pad buttons (presses queued for `simulation_tick`).
    poll_range_split_raw(now_ms, auto_mode, cfg_preset, pad_state.buttons);

    // Queue rising-edge shift for `simulation_tick` AND apply immediately to physics atomics (< 16 ms!).
    if up_edge || down_edge {
        let delta: i32 = if up_edge { 1 } else { -1 };
        HOOK_LAST_CTRL_SHIFT_MS.store(now_ms, Ordering::Relaxed);
        HOOK_PENDING_SHIFT_DELTA.fetch_add(delta, Ordering::AcqRel);

        let top_gear = HOOK_TOP_GEAR.load(Ordering::Relaxed).clamp(1, 8);
        let cur_gear = HOOK_LOGICAL_GEAR.load(Ordering::Relaxed).clamp(-1, top_gear);
        let target = (cur_gear + delta).clamp(-1, top_gear);
        // Automatic mode: the selector is moved by `simulation_tick` (P lockout, range modes).
        if !auto_mode
            && target != cur_gear
            && (!manual_clutch || clutch_held_now || ext_clutch_can_shift || target == 0)
        {
            HOOK_LOGICAL_GEAR.store(target, Ordering::Relaxed);
            if target == 0 || clutch_held_now {
                HOOK_FREE_REV_ACTIVE.store(true, Ordering::Release);
                HOOK_MODE.store(HOOK_MODE_DISENGAGED, Ordering::Release);
                publish_ctrl_override(CTRL_OVERRIDE_THROTTLE_ONLY, 0.0, 0.0);
                mode = HOOK_MODE_DISENGAGED;
            } else {
                let g_idx = if target < 0 {
                    HOOK_REV_IDX.load(Ordering::Relaxed)
                } else {
                    HOOK_FIRST_FWD_IDX.load(Ordering::Relaxed) + (target - 1)
                };
                HOOK_FREE_REV_ACTIVE.store(false, Ordering::Release);
                HOOK_FREE_REV_THROTTLE_BITS.store(0, Ordering::Relaxed);
                HOOK_FREE_REV_OMEGA_BITS.store(0, Ordering::Relaxed);
                HOOK_TARGET_GEAR.store(g_idx, Ordering::Relaxed);
                HOOK_IS_REVERSE.store(target < 0, Ordering::Relaxed);
                HOOK_MODE.store(HOOK_MODE_LOCKED_GEAR, Ordering::Release);
                mode = HOOK_MODE_LOCKED_GEAR;
            }
        }
    }

    // Reconcile 60 Hz clutch press / clutch release / shift-cut expiry immediately on frame 0!
    let stalled = HOOK_STALLED.load(Ordering::Relaxed);
    let engine_off = HOOK_ENGINE_OFF.load(Ordering::Relaxed);
    let shift_cut_enabled = HOOK_SHIFT_THROTTLE_CUT.load(Ordering::Relaxed);
    let in_shift_cut = is_shift_cut_active(
        now_ms,
        HOOK_SHIFT_CUT_UNTIL_MS.load(Ordering::Relaxed),
        shift_cut_enabled,
    );
    let logical_gear = HOOK_LOGICAL_GEAR.load(Ordering::Relaxed);
    let should_disengage = stalled
        || engine_off
        || should_disengage_drivetrain(logical_gear as i8, clutch_held_now, in_shift_cut);

    if auto_mode {
        // Automatic mode: P/N/R/1/2/D transitions are published by `simulation_tick`.
    } else if should_disengage {
        if mode != HOOK_MODE_DISENGAGED {
            mode = HOOK_MODE_DISENGAGED;
            let free_rev = !stalled && !engine_off && (logical_gear == 0 || clutch_held_now);
            HOOK_FREE_REV_ACTIVE.store(free_rev, Ordering::Release);
            HOOK_MODE.store(HOOK_MODE_DISENGAGED, Ordering::Release);
            publish_ctrl_override(CTRL_OVERRIDE_THROTTLE_ONLY, 0.0, 0.0);
        }
    } else if mode == HOOK_MODE_DISENGAGED {
        // Clutch just released or shift cut just ended while in gear: engage on frame 0 (< 16 ms)!
        let g_idx = if logical_gear < 0 {
            HOOK_REV_IDX.load(Ordering::Relaxed)
        } else {
            HOOK_FIRST_FWD_IDX.load(Ordering::Relaxed) + (logical_gear - 1)
        };
        HOOK_FREE_REV_ACTIVE.store(false, Ordering::Release);
        HOOK_FREE_REV_THROTTLE_BITS.store(0, Ordering::Relaxed);
        HOOK_TARGET_GEAR.store(g_idx, Ordering::Relaxed);
        HOOK_IS_REVERSE.store(logical_gear < 0, Ordering::Relaxed);
        HOOK_MODE.store(HOOK_MODE_LOCKED_GEAR, Ordering::Release);
        mode = HOOK_MODE_LOCKED_GEAR;
    }

    if mode == HOOK_MODE_DISENGAGED {
        if HOOK_FREE_REV_ACTIVE.load(Ordering::Acquire) {
            HOOK_FREE_REV_THROTTLE_BITS.store(
                if throttle_in > 0.02 { throttle_in } else { 0.0 }.to_bits(),
                Ordering::Relaxed,
            );
        }
        // Keep `INPUT_VEH_ACCELERATE` continuously disabled at 60 Hz (`also_related = false`)
        // so GTA VI cannot read R2/RT/W directly between home-thread ticks, while `INPUT_FRONTEND_RT`
        // remains enabled for smooth DualSense free-revving!
        disable_control_raw(CTRL_VEH_ACCELERATE);
    }

    // v0.4.6 trace: one line per throttle press while disengaged, naming the source that read it.
    let revving = !auto_mode && mode == HOOK_MODE_DISENGAGED && throttle_in > 0.05;
    let was_revving = HOOK_REV_TRACE_PREV.load(Ordering::Relaxed);
    if !revving && was_revving {
        let peak = f32::from_bits(HOOK_REV_PEAK_OMEGA_BITS.swap(0, Ordering::Relaxed));
        let rpm = if peak.is_finite() { (peak * RAD_S_TO_RPM).clamp(0.0, 20_000.0) as u32 } else { 0 };
        HOOK_REV_RELEASE_RPM.store(rpm, Ordering::Release);
        let audio = f32::from_bits(HOOK_AUDIO_THROTTLE_PEAK_BITS.swap(0, Ordering::Relaxed));
        HOOK_REV_RELEASE_AUDIO.store(
            if audio.is_finite() { (audio.clamp(0.0, 1.0) * 100.0) as u32 } else { 0 },
            Ordering::Release,
        );
        let smoke = f32::from_bits(HOOK_EXHAUST_FX_THROTTLE_PEAK_BITS.swap(0, Ordering::Relaxed));
        HOOK_REV_RELEASE_SMOKE.store(
            if smoke.is_finite() { (smoke.clamp(0.0, 1.0) * 100.0) as u32 } else { 0 },
            Ordering::Release,
        );
        HOOK_REV_RELEASE_SMOKE_READS.store(HOOK_EXHAUST_FX_READS.swap(0, Ordering::Relaxed), Ordering::Release);
        HOOK_REV_RELEASE_SLIP_READS.store(HOOK_EXHAUST_SLIP_READS.swap(0, Ordering::Relaxed), Ordering::Release);
        let load = f32::from_bits(HOOK_LOAD_PEAK_BITS.swap(0, Ordering::Relaxed));
        HOOK_REV_RELEASE_LOAD.store(
            if load.is_finite() { (load.clamp(0.0, 1.0) * 100.0) as u32 } else { 0 },
            Ordering::Release,
        );
        HOOK_REV_RELEASE_SEQ.fetch_add(1, Ordering::AcqRel);
    }
    if revving && !was_revving {
        HOOK_REV_PEAK_OMEGA_BITS.store(0, Ordering::Relaxed);
        HOOK_EXHAUST_FX_THROTTLE_PEAK_BITS.store(0, Ordering::Relaxed);
        HOOK_EXHAUST_FX_READS.store(0, Ordering::Relaxed);
        HOOK_EXHAUST_SLIP_READS.store(0, Ordering::Relaxed);
        HOOK_LOAD_PEAK_BITS.store(0, Ordering::Relaxed);
        let bits = rev_trace_bits(
            rt_vals,
            pad_rt,
            w_down,
            throttle_in,
            HOOK_LOGICAL_GEAR.load(Ordering::Relaxed),
            clutch_held_now,
            HOOK_FREE_REV_ACTIVE.load(Ordering::Relaxed),
        );
        HOOK_REV_TRACE_BITS.store(bits, Ordering::Release);
        HOOK_REV_TRACE_SEQ.fetch_add(1, Ordering::AcqRel);
    }
    HOOK_REV_TRACE_PREV.store(revving, Ordering::Relaxed);

    PhysicsInputSnapshot {
        mode,
        throttle_in,
        brake_in,
        handbrake,
    }
}

/// Real `CTransmission::Update` physics-thread hook (`0x0519_8B80` -> `0x0519_98F0`).
///
/// Runs synchronously on every physics sub-step. Non-player vehicles pass straight through with
/// a single atomic pointer compare. For the player's active vehicle, enforces manual gear lock
/// (`min/max_gear_clamp`, `current_gear`, `target_gear`, `effective_gear_ratio`) or true clutch
/// disengagement (`clutch = 0.0`, `clutch_target = 0.0`, `clutch_slipping = 1`).
#[allow(clippy::too_many_arguments)]
extern "C" fn hooked_transmission_update(
    trans: usize,
    throttle: f32,
    idle_omega: f32,
    max_omega: f32,
    s0: u64,
    s1: u64,
    s2: u64,
    s3: u64,
    s4: u64,
    s5: u64,
    s6: u64,
    s7: u64,
    s8: u64,
    s9: u64,
) {
    type OrigFn = extern "C" fn(
        usize, f32, f32, f32,
        u64, u64, u64, u64, u64, u64, u64, u64, u64, u64,
    );

    // SAFETY: `TRANS_UPDATE_ORIG_RVA` signature verified before installing the call-site hook.
    let orig: OrigFn = unsafe { core::mem::transmute(game_addr(TRANS_UPDATE_ORIG_RVA)) };
    HOOK_CALL_MS.store(sys::now_ms(), Ordering::Relaxed);

    let target_trans = TARGET_TRANS_PTR.load(Ordering::Acquire);
    let mode = HOOK_MODE.load(Ordering::Acquire);

    if target_trans == 0 || trans != target_trans || mode == HOOK_MODE_OFF {
        orig(trans, throttle, idle_omega, max_omega, s0, s1, s2, s3, s4, s5, s6, s7, s8, s9);
        return;
    }

    // Publish the vehicle's live `CTransmission::Update` omega bounds so both the 60 Hz HUD and
    // home-thread `read_live_engine_rpm` normalize against the exact per-vehicle rev range.
    if idle_omega.is_finite() && idle_omega > 1.0 && idle_omega < 1000.0 {
        HOOK_TRANS_IDLE_OMEGA_BITS.store(idle_omega.to_bits(), Ordering::Relaxed);
    }
    if max_omega.is_finite() && max_omega >= 10.0 && max_omega <= 2500.0 {
        HOOK_TRANS_MAX_OMEGA_BITS.store(max_omega.to_bits(), Ordering::Relaxed);
    }

    // 60 Hz controller/keyboard polling, conflict suppression, and instant clutch engagement.
    let now_ms = sys::now_ms();
    let input = poll_controls_from_physics(now_ms, mode);
    let mode = input.mode;
    let throttle_in = input.throttle_in;
    let brake_in = input.brake_in;
    let handbrake = input.handbrake;

    // SAFETY: `trans` is a live `CTransmission*` passed directly by GTA VI's physics loop.
    unsafe {
        let num_gears = engine::rd::<i32>(trans + TRANS_NUM_GEARS_OFF);
        let is_cvt = engine::rd::<u8>(trans + TRANS_IS_CVT_OFF);
        if num_gears < 2 || num_gears > 16 || is_cvt != 0 {
            orig(trans, throttle, idle_omega, max_omega, s0, s1, s2, s3, s4, s5, s6, s7, s8, s9);
            return;
        }

        let prev_mode = HOOK_PREV_MODE.swap(mode, Ordering::AcqRel);
        let max_idx = num_gears - 1;
        let mut eff_throttle = throttle;

        let mut pre_disengaged_eng: Option<(usize, f32, f32, f32)> = None;

        if mode == HOOK_MODE_DISENGAGED {
            HOOK_CREEP_ACTIVE.store(false, Ordering::Release);
            HOOK_BURNOUT_ACTIVE.store(false, Ordering::Release);
            HOOK_BURNOUT_REV_RATIO_BITS.store(0, Ordering::Relaxed);
            // ALWAYS pass 0.0 throttle to `CTransmission::Update` while disengaged so GTA VI's
            // drivetrain produces ZERO wheel drive torque in Neutral or while holding Clutch.
            eff_throttle = 0.0;
            // Hold the highest valid forward gear index while disengaged so ratios stay non-zero
            // (no div-by-zero) while minimizing any residual viscous drag, and keep clutch
            // completely open both before and after `orig` runs.
            let hold = HOOK_NEUTRAL_HOLD_GEAR.load(Ordering::Relaxed).clamp(0, max_idx);
            engine::wr::<i32>(trans + TRANS_MIN_GEAR_CLAMP_OFF, hold);
            engine::wr::<i32>(trans + TRANS_MAX_GEAR_CLAMP_OFF, hold);
            engine::wr::<i32>(trans + TRANS_CURRENT_GEAR_OFF, hold);
            engine::wr::<i32>(trans + TRANS_TARGET_GEAR_OFF, hold);
            engine::wr::<f32>(trans + TRANS_SHIFT_TIMER_OFF, 0.0);
            engine::wr::<f32>(trans + TRANS_CLUTCH_OFF, 0.0);
            engine::wr::<f32>(trans + TRANS_CLUTCH_TARGET_OFF, 0.0);
            engine::wr::<u8>(trans + TRANS_CLUTCH_SLIPPING_OFF, 1);

            // Isolate our free-revving `CEngine::omega` from `CTransmission::Update`!
            // Save the current engine speed (for initial seeding on entry) and temporarily clamp
            // `CEngine::omega` to `eff_idle` BEFORE `orig(...)` runs so high free-rev RPM can
            // NEVER leak into wheel drive torque or maintain coasting speed while rolling!
            if HOOK_FREE_REV_ACTIVE.load(Ordering::Acquire) {
                let c_eng = HOOK_CENGINE_PTR.load(Ordering::Acquire);
                if plausible(c_eng) {
                    let cur_omega = engine::rd::<f32>(c_eng + CENGINE_OMEGA_OFF);
                    let eng_max = engine::rd::<f32>(c_eng + CENGINE_MAX_OMEGA_OFF);
                    let eng_idle_raw = engine::rd::<f32>(c_eng + CENGINE_IDLE_OMEGA_OFF);
                    if let Some((eff_idle, eff_max)) =
                        resolve_engine_omega_bounds(eng_idle_raw, eng_max, idle_omega, max_omega)
                    {
                        pre_disengaged_eng = Some((c_eng, cur_omega, eff_idle, eff_max));
                        engine::wr::<f32>(c_eng + CENGINE_OMEGA_OFF, eff_idle);
                    }
                }
            }
        } else if mode == HOOK_MODE_LOCKED_GEAR {
            let g_idx = HOOK_TARGET_GEAR.load(Ordering::Relaxed).clamp(0, max_idx);
            let is_rev = HOOK_IS_REVERSE.load(Ordering::Relaxed);
            let first_fwd = HOOK_FIRST_FWD_IDX.load(Ordering::Relaxed);
            let is_launch_gear = is_rev || g_idx == first_fwd;
            let logical_gear: i8 = if is_rev {
                -1
            } else {
                (g_idx - first_fwd + 1).clamp(1, 8) as i8
            };
            let target_ctrl = TARGET_CTRL_PTR.load(Ordering::Acquire);
            let launch_mode =
                LaunchBiteMode::from_i64(HOOK_LAUNCH_BITE_MODE.load(Ordering::Relaxed) as i64);
            let airborne = HOOK_AIRBORNE.load(Ordering::Relaxed);
            let stalled = HOOK_STALLED.load(Ordering::Relaxed);
            let (fwd_speed, fwd_z) = read_live_veh_motion();

            let mut handled_channels_this_frame = false;

            if prev_mode == HOOK_MODE_DISENGAGED {
                // Frame-0 engagement handback (clutch-drop, N -> 1st/R, or shift-cut end):
                // IMMEDIATELY clear any lingering 350 ms disengaged `KEY_THROTTLE = 0.0` override
                // and arm `LaunchBiteState` on frame 0 (< 16 ms) with ZERO hesitation!
                let last_rev_ms = HOOK_LAST_REV_MS.load(Ordering::Relaxed);
                let last_rev = f32::from_bits(HOOK_LAST_REV_RATIO_BITS.load(Ordering::Relaxed));
                let rev_fresh = last_rev_ms > 0
                    && now_ms.saturating_sub(last_rev_ms) <= LAUNCH_REV_FRESH_MS;
                let handback = resolve_instant_engagement_handback(
                    is_rev,
                    is_launch_gear,
                    launch_mode,
                    last_rev,
                    rev_fresh,
                    throttle_in,
                    brake_in,
                    fwd_speed,
                    handbrake,
                    airborne,
                );
                match handback {
                    InstantHandbackAction::LaunchDrive {
                        cmd_throttle,
                        cmd_brake,
                        eff_throttle: launch_eff,
                        arm_launch,
                        launch_rev_ratio,
                        launch_dir,
                    } => {
                        if arm_launch {
                            publish_launch_bite_atomics(
                                now_ms,
                                launch_mode.duration_ms(),
                                launch_rev_ratio,
                                launch_dir as i32,
                            );
                        }
                        publish_ctrl_override(CTRL_OVERRIDE_FORCE, cmd_throttle, cmd_brake);
                        set_vehicle_channels_ctrl(
                            target_ctrl,
                            Some(cmd_throttle),
                            Some(cmd_brake),
                            CHANNEL_OVERRIDE_TTL_MS,
                        );
                        eff_throttle = launch_eff;
                    }
                    InstantHandbackAction::ReverseDrive {
                        cmd_throttle,
                        cmd_brake,
                        eff_throttle: rev_eff,
                    } => {
                        publish_ctrl_override(CTRL_OVERRIDE_FORCE, cmd_throttle, cmd_brake);
                        set_vehicle_channels_ctrl(
                            target_ctrl,
                            Some(cmd_throttle),
                            Some(cmd_brake),
                            CHANNEL_OVERRIDE_TTL_MS,
                        );
                        eff_throttle = rev_eff;
                    }
                    InstantHandbackAction::ClearToPassThrough {
                        eff_throttle: fwd_eff,
                    } => {
                        publish_ctrl_override(CTRL_OVERRIDE_OFF, 0.0, 0.0);
                        clear_vehicle_channel_override_ctrl(target_ctrl, throttle_in, brake_in);
                        eff_throttle = throttle.max(fwd_eff);
                    }
                }
                handled_channels_this_frame = true;
                HOOK_CREEP_ACTIVE.store(false, Ordering::Release);
                HOOK_FREE_REV_OMEGA_BITS.store(0, Ordering::Relaxed);
                HOOK_FREE_REV_BOUNCE_MS.store(0, Ordering::Relaxed);
            }

            // 60 Hz burnout tracking & instant brake-release launch handback (eliminates the
            // ~250 ms stale `KEY_BRAKE = 1.0` hold when releasing brake from a burnout!).
            let in_burnout = !airborne
                && is_launch_gear
                && throttle_in > 0.10
                && brake_in > 0.10
                && fwd_speed.abs() < 3.0;
            if in_burnout {
                HOOK_BURNOUT_ACTIVE.store(true, Ordering::Release);
                HOOK_CREEP_ACTIVE.store(false, Ordering::Release);
                let c_eng = HOOK_CENGINE_PTR.load(Ordering::Acquire);
                let live_rpm_norm = if plausible(c_eng) {
                    let cur_omega = engine::rd::<f32>(c_eng + CENGINE_OMEGA_OFF);
                    let eng_max = engine::rd::<f32>(c_eng + CENGINE_MAX_OMEGA_OFF);
                    let eng_idle_raw = engine::rd::<f32>(c_eng + CENGINE_IDLE_OMEGA_OFF);
                    resolve_engine_omega_bounds(eng_idle_raw, eng_max, idle_omega, max_omega)
                        .map(|(e_idle, e_max)| ((cur_omega - e_idle) / (e_max - e_idle)).clamp(0.0, 1.0))
                        .unwrap_or(0.0)
                } else {
                    0.0
                };
                let prev_rev = f32::from_bits(HOOK_BURNOUT_REV_RATIO_BITS.load(Ordering::Relaxed));
                let target_rev = live_rpm_norm.max(throttle_in * 0.80).clamp(0.0, 1.0);
                let next_rev = (if prev_rev.is_finite() { prev_rev } else { 0.0 })
                    .max(target_rev)
                    .clamp(0.0, 1.0);
                HOOK_BURNOUT_REV_RATIO_BITS.store(next_rev.to_bits(), Ordering::Relaxed);

                let burnout_t = if is_rev { -throttle_in } else { throttle_in };
                publish_ctrl_override(CTRL_OVERRIDE_FORCE, burnout_t, brake_in);
                set_vehicle_channels_ctrl(
                    target_ctrl,
                    Some(burnout_t),
                    Some(brake_in),
                    CHANNEL_OVERRIDE_TTL_MS,
                );
                eff_throttle = burnout_t;
                handled_channels_this_frame = true;
            } else if HOOK_BURNOUT_ACTIVE.swap(false, Ordering::AcqRel) {
                // Burnout brake JUST released: clear brake to 0.0 & launch on frame 0 (< 16 ms)!
                let burnout_rev =
                    f32::from_bits(HOOK_BURNOUT_REV_RATIO_BITS.swap(0, Ordering::AcqRel));
                let handback = resolve_instant_engagement_handback(
                    is_rev,
                    is_launch_gear,
                    launch_mode,
                    burnout_rev,
                    true,
                    throttle_in,
                    brake_in,
                    fwd_speed,
                    handbrake,
                    airborne,
                );
                match handback {
                    InstantHandbackAction::LaunchDrive {
                        cmd_throttle,
                        cmd_brake,
                        eff_throttle: launch_eff,
                        arm_launch,
                        launch_rev_ratio,
                        launch_dir,
                    } => {
                        if arm_launch {
                            publish_launch_bite_atomics(
                                now_ms,
                                launch_mode.duration_ms(),
                                launch_rev_ratio,
                                launch_dir as i32,
                            );
                        }
                        publish_ctrl_override(CTRL_OVERRIDE_FORCE, cmd_throttle, cmd_brake);
                        set_vehicle_channels_ctrl(
                            target_ctrl,
                            Some(cmd_throttle),
                            Some(cmd_brake),
                            CHANNEL_OVERRIDE_TTL_MS,
                        );
                        eff_throttle = launch_eff;
                    }
                    InstantHandbackAction::ReverseDrive {
                        cmd_throttle,
                        cmd_brake,
                        eff_throttle: rev_eff,
                    } => {
                        publish_ctrl_override(CTRL_OVERRIDE_FORCE, cmd_throttle, cmd_brake);
                        set_vehicle_channels_ctrl(
                            target_ctrl,
                            Some(cmd_throttle),
                            Some(cmd_brake),
                            CHANNEL_OVERRIDE_TTL_MS,
                        );
                        eff_throttle = rev_eff;
                    }
                    InstantHandbackAction::ClearToPassThrough {
                        eff_throttle: fwd_eff,
                    } => {
                        publish_ctrl_override(CTRL_OVERRIDE_OFF, 0.0, 0.0);
                        clear_vehicle_channel_override_ctrl(target_ctrl, throttle_in, brake_in);
                        eff_throttle = throttle.max(fwd_eff);
                    }
                }
                handled_channels_this_frame = true;
            }

            // Active Launch Bite window (60 Hz): hold full drivetrain throttle & zero brake so
            // GTA VI's brake/reverse hysteresis can NEVER bog or delay the launch!
            let launch_until = HOOK_LAUNCH_UNTIL_MS.load(Ordering::Acquire);
            let mut launch_active = false;
            if launch_until > 0 {
                let launch_start = HOOK_LAUNCH_START_MS.load(Ordering::Relaxed);
                let launch_dir = HOOK_LAUNCH_DIR.load(Ordering::Relaxed);
                let elapsed = now_ms.saturating_sub(launch_start);
                let dir_matches = (is_rev && launch_dir == -1) || (!is_rev && launch_dir == 1);
                if now_ms >= launch_until
                    || !dir_matches
                    || !is_launch_gear
                    || launch_mode == LaunchBiteMode::Off
                    || airborne
                    || handbrake
                    || brake_in >= 0.08
                    || (elapsed >= 60 && throttle_in < 0.10)
                {
                    HOOK_LAUNCH_UNTIL_MS.store(0, Ordering::Release);
                    HOOK_LAUNCH_DIR.store(0, Ordering::Relaxed);
                    if !is_rev && !handled_channels_this_frame {
                        publish_ctrl_override(CTRL_OVERRIDE_OFF, 0.0, 0.0);
                        clear_vehicle_channel_override_ctrl(target_ctrl, throttle_in, brake_in);
                    }
                } else {
                    launch_active = true;
                    HOOK_CREEP_ACTIVE.store(false, Ordering::Release);
                    if !handled_channels_this_frame {
                        let drive_mag = throttle_in.max(0.95).clamp(0.0, 1.0);
                        let signed_t = if is_rev { -drive_mag } else { drive_mag };
                        publish_ctrl_override(CTRL_OVERRIDE_FORCE, signed_t, 0.0);
                        set_vehicle_channels_ctrl(
                            target_ctrl,
                            Some(signed_t),
                            Some(0.0),
                            CHANNEL_OVERRIDE_TTL_MS,
                        );
                        eff_throttle = signed_t;
                        handled_channels_this_frame = true;
                    }
                }
            }

            // Real wheel-turning 60 Hz Clutch Creep (1st gear & Reverse):
            // Feeds a gentle proportional `KEY_THROTTLE` straight into GTA VI's real drivetrain
            // solver so the wheels visibly spin and drive the car smoothly at 60 Hz!
            if !handled_channels_this_frame && !launch_active && !in_burnout {
                let creep_mode =
                    ClutchCreepMode::from_u8(HOOK_CLUTCH_CREEP_MODE.load(Ordering::Relaxed));
                let creep_t = compute_clutch_creep_throttle(
                    creep_mode,
                    logical_gear,
                    fwd_speed,
                    fwd_z,
                    throttle_in,
                    brake_in,
                    handbrake,
                    airborne,
                    stalled,
                );
                if creep_t != 0.0 {
                    HOOK_CREEP_ACTIVE.store(true, Ordering::Release);
                    publish_ctrl_override(CTRL_OVERRIDE_FORCE, creep_t, 0.0);
                    set_vehicle_channels_ctrl(
                        target_ctrl,
                        Some(creep_t),
                        Some(0.0),
                        CHANNEL_OVERRIDE_TTL_MS,
                    );
                    eff_throttle = creep_t;
                    handled_channels_this_frame = true;
                } else if HOOK_CREEP_ACTIVE.swap(false, Ordering::AcqRel) {
                    if !is_rev && brake_in <= 0.05 {
                        publish_ctrl_override(CTRL_OVERRIDE_OFF, 0.0, 0.0);
                        clear_vehicle_channel_override_ctrl(target_ctrl, throttle_in, brake_in);
                    }
                }
            }

            // 60 Hz stale brake-override release: if `simulation_tick` left `CTRL_OVERRIDE_FORCE`
            // active (e.g. `PreventAutoReverse` when stopped on brake) and the player has now
            // released the brake, clear immediately on frame 0 so takeoff is instant!
            if !handled_channels_this_frame && !launch_active && !in_burnout && !is_rev {
                if HOOK_CTRL_MODE.load(Ordering::Acquire) == CTRL_OVERRIDE_FORCE && brake_in <= 0.05
                {
                    publish_ctrl_override(CTRL_OVERRIDE_OFF, 0.0, 0.0);
                    clear_vehicle_channel_override_ctrl(target_ctrl, throttle_in, brake_in);
                    eff_throttle = throttle.max(throttle_in);
                }
            }

            engine::wr::<i32>(trans + TRANS_MIN_GEAR_CLAMP_OFF, g_idx);
            engine::wr::<i32>(trans + TRANS_MAX_GEAR_CLAMP_OFF, g_idx);
            engine::wr::<i32>(trans + TRANS_CURRENT_GEAR_OFF, g_idx);
            engine::wr::<i32>(trans + TRANS_TARGET_GEAR_OFF, g_idx);
            engine::wr::<f32>(trans + TRANS_SHIFT_TIMER_OFF, 0.0);

            // Transitioning from Neutral/Clutch -> In Gear: restore clutch engagement cleanly
            // so `CTransmission` never stays stuck at `clutch == 0.0`.
            let ext_pedal = if HOOK_AUTO_MODE.load(Ordering::Relaxed) {
                0.0
            } else {
                ext_clutch_pedal_now(now_ms)
            };
            let ext_eng = analog_clutch_engagement(ext_pedal);
            if ext_eng < 0.999 {
                engine::wr::<f32>(trans + TRANS_CLUTCH_OFF, ext_eng);
                engine::wr::<f32>(trans + TRANS_CLUTCH_TARGET_OFF, ext_eng);
                engine::wr::<u8>(trans + TRANS_CLUTCH_SLIPPING_OFF, 1);
                eff_throttle *= ext_eng;
            } else if prev_mode == HOOK_MODE_DISENGAGED {
                engine::wr::<f32>(trans + TRANS_CLUTCH_OFF, 1.0);
                engine::wr::<f32>(trans + TRANS_CLUTCH_TARGET_OFF, 1.0);
                engine::wr::<u8>(trans + TRANS_CLUTCH_SLIPPING_OFF, 0);
            }

            // In Reverse, never let `CTransmission` see positive throttle (which triggers
            // auto-shift-to-1st logic).
            if is_rev && eff_throttle > 0.0 {
                eff_throttle = -eff_throttle;
            }
        }

        if mode == HOOK_MODE_AUTO_RANGE {
            // Automatic `D` / `2` / `1`: only clamp the range and let the game's own gearbox
            // pick and shift gears (native shift timing, audio and shift pops). The box clamps
            // its next target gear (+0xCC) into [min +0xDC, max +0xD8] at the end of
            // `CTransmission_UpdateGeared` (0x145199C60); the current gear is re-clamped after
            // `orig` below so a range can never be left, even on frames that skip that clamp.
            HOOK_CREEP_ACTIVE.store(false, Ordering::Release);
            let first_fwd = HOOK_FIRST_FWD_IDX.load(Ordering::Relaxed).clamp(0, max_idx);
            let range_top = HOOK_AUTO_RANGE_TOP.load(Ordering::Relaxed).max(1);
            let hi = (first_fwd + range_top - 1).clamp(first_fwd, max_idx);
            engine::wr::<i32>(trans + TRANS_MIN_GEAR_CLAMP_OFF, first_fwd);
            engine::wr::<i32>(trans + TRANS_MAX_GEAR_CLAMP_OFF, hi);
            let (fwd_speed, _) = read_live_veh_motion();
            let cur = engine::rd::<i32>(trans + TRANS_CURRENT_GEAR_OFF);
            let fresh = prev_mode != HOOK_MODE_AUTO_RANGE;
            if (fresh && fwd_speed.abs() < 3.0) || cur < first_fwd || cur > hi {
                // Pulling away (or leaving N/R/P where the box sat in another gear): start in 1st
                // or the nearest gear inside the range.
                let g = if fresh && fwd_speed.abs() < 3.0 { first_fwd } else { cur.clamp(first_fwd, hi) };
                engine::wr::<i32>(trans + TRANS_CURRENT_GEAR_OFF, g);
                engine::wr::<i32>(trans + TRANS_TARGET_GEAR_OFF, g);
            }
            if prev_mode == HOOK_MODE_DISENGAGED {
                engine::wr::<f32>(trans + TRANS_CLUTCH_OFF, 1.0);
                engine::wr::<f32>(trans + TRANS_CLUTCH_TARGET_OFF, 1.0);
                engine::wr::<u8>(trans + TRANS_CLUTCH_SLIPPING_OFF, 0);
            }
            let target_ctrl = TARGET_CTRL_PTR.load(Ordering::Acquire);
            if fresh
                || (HOOK_CTRL_MODE.load(Ordering::Acquire) == CTRL_OVERRIDE_FORCE && brake_in <= 0.05)
            {
                // Hand the pedals back on frame 0 (and release a stale stopped-on-brake hold).
                publish_ctrl_override(CTRL_OVERRIDE_OFF, 0.0, 0.0);
                clear_vehicle_channel_override_ctrl(target_ctrl, throttle_in, brake_in);
            }
            // Never let the box see a reverse request in a forward range.
            eff_throttle = eff_throttle.max(0.0);
        }

        // Run GTA VI's real `CTransmission::Update` with our locked clamp & gear.
        orig(trans, eff_throttle, idle_omega, max_omega, s0, s1, s2, s3, s4, s5, s6, s7, s8, s9);

        // Enforce post-update invariants before `GetEffectiveGearRatio` and the clutch solver run.
        if mode == HOOK_MODE_DISENGAGED {
            engine::wr::<f32>(trans + TRANS_CLUTCH_OFF, 0.0);
            engine::wr::<f32>(trans + TRANS_CLUTCH_TARGET_OFF, 0.0);
            engine::wr::<u8>(trans + TRANS_CLUTCH_SLIPPING_OFF, 1);

            // Restore and advance our unloaded flywheel `CEngine::omega` AFTER `orig(...)`
            // so tachometer RPM and exhaust audio rev freely while the vehicle coasts down
            // naturally with zero wheel propulsion!
            if let Some((c_eng, pre_cur_omega, eff_idle, eff_max)) = pre_disengaged_eng {
                let now_ms = sys::now_ms();
                let stored = f32::from_bits(HOOK_FREE_REV_OMEGA_BITS.load(Ordering::Relaxed));
                let next_omega = if prev_mode != HOOK_MODE_DISENGAGED
                    || !stored.is_finite()
                    || stored <= 0.0
                {
                    let seed = if pre_cur_omega.is_finite() {
                        pre_cur_omega.clamp(eff_idle, eff_max)
                    } else {
                        eff_idle
                    };
                    HOOK_FREE_REV_OMEGA_BITS.store(seed.to_bits(), Ordering::Relaxed);
                    HOOK_FREE_REV_LAST_MS.store(now_ms, Ordering::Relaxed);
                    HOOK_FREE_REV_BOUNCE_MS.store(0, Ordering::Relaxed);
                    seed
                } else {
                    let last_ms = HOOK_FREE_REV_LAST_MS.load(Ordering::Relaxed);
                    let dt_ms = now_ms.saturating_sub(last_ms).min(100);
                    if dt_ms > 0 {
                        HOOK_FREE_REV_LAST_MS.store(now_ms, Ordering::Relaxed);
                        let free_rev_t =
                            f32::from_bits(HOOK_FREE_REV_THROTTLE_BITS.load(Ordering::Relaxed))
                                .clamp(0.0, 1.0);
                        let rev_lim = HOOK_REV_LIMITER_ENABLED.load(Ordering::Relaxed);
                        let mut bounce_ms = HOOK_FREE_REV_BOUNCE_MS.load(Ordering::Relaxed);
                        let w = step_free_rev_omega(
                            stored,
                            eff_idle,
                            eff_max,
                            free_rev_t,
                            dt_ms as f32 / 1000.0,
                            rev_lim,
                            &mut bounce_ms,
                            dt_ms,
                        );
                        HOOK_FREE_REV_BOUNCE_MS.store(bounce_ms, Ordering::Relaxed);
                        HOOK_FREE_REV_OMEGA_BITS.store(w.to_bits(), Ordering::Relaxed);
                        // Positive finite f32 bits order like the values.
                        if w.is_finite() && w > 0.0 {
                            HOOK_REV_PEAK_OMEGA_BITS.fetch_max(w.to_bits(), Ordering::Relaxed);
                        }
                        w
                    } else {
                        stored
                    }
                };
                engine::wr::<f32>(c_eng + CENGINE_OMEGA_OFF, next_omega);
                let rev_ratio = ((next_omega - eff_idle) / (eff_max - eff_idle)).clamp(0.0, 1.0);
                HOOK_LAST_REV_RATIO_BITS.store(rev_ratio.to_bits(), Ordering::Relaxed);
                HOOK_LAST_REV_MS.store(now_ms, Ordering::Relaxed);
            }
        } else if mode == HOOK_MODE_AUTO_RANGE {
            // v0.4.1: hold the selected range (`1` = 1st only, `2` = 1st-2nd) after the box ran.
            let first_fwd = HOOK_FIRST_FWD_IDX.load(Ordering::Relaxed).clamp(0, max_idx);
            let range_top = HOOK_AUTO_RANGE_TOP.load(Ordering::Relaxed).max(1);
            let hi = (first_fwd + range_top - 1).clamp(first_fwd, max_idx);
            engine::wr::<i32>(trans + TRANS_MIN_GEAR_CLAMP_OFF, first_fwd);
            engine::wr::<i32>(trans + TRANS_MAX_GEAR_CLAMP_OFF, hi);
            let cur = engine::rd::<i32>(trans + TRANS_CURRENT_GEAR_OFF);
            let tgt = engine::rd::<i32>(trans + TRANS_TARGET_GEAR_OFF);
            let (cur_c, tgt_c) = clamp_auto_range_gears(cur, tgt, first_fwd, hi);
            if cur_c != cur {
                engine::wr::<i32>(trans + TRANS_CURRENT_GEAR_OFF, cur_c);
                let ratios_ptr = engine::rd::<usize>(trans + TRANS_RATIOS_PTR_OFF);
                if plausible(ratios_ptr) {
                    let ratio = engine::rd::<f32>(ratios_ptr + (cur_c as usize) * 4);
                    let final_drive = engine::rd::<f32>(trans + TRANS_FINAL_DRIVE_OFF);
                    let eff = ratio * final_drive;
                    if eff.is_finite() && eff.abs() > 1e-4 {
                        engine::wr::<f32>(trans + TRANS_EFF_RATIO_OFF, eff);
                    }
                }
            }
            if tgt_c != tgt {
                engine::wr::<i32>(trans + TRANS_TARGET_GEAR_OFF, tgt_c);
            }
        } else if mode == HOOK_MODE_LOCKED_GEAR {
            let g_idx = HOOK_TARGET_GEAR.load(Ordering::Relaxed).clamp(0, max_idx);
            engine::wr::<i32>(trans + TRANS_CURRENT_GEAR_OFF, g_idx);
            engine::wr::<i32>(trans + TRANS_TARGET_GEAR_OFF, g_idx);
            // v0.4.22: hold analog wheel clutch slip ratio through GTA VI's post-update clutch solver.
            let ext_pedal = if HOOK_AUTO_MODE.load(Ordering::Relaxed) {
                0.0
            } else {
                ext_clutch_pedal_now(now_ms)
            };
            let ext_eng = analog_clutch_engagement(ext_pedal);
            if ext_eng < 0.999 {
                engine::wr::<f32>(trans + TRANS_CLUTCH_OFF, ext_eng);
                engine::wr::<f32>(trans + TRANS_CLUTCH_TARGET_OFF, ext_eng);
                engine::wr::<u8>(trans + TRANS_CLUTCH_SLIPPING_OFF, 1);
            }
            let ratios_ptr = engine::rd::<usize>(trans + TRANS_RATIOS_PTR_OFF);
            if plausible(ratios_ptr) {
                let ratio = engine::rd::<f32>(ratios_ptr + (g_idx as usize) * 4);
                let final_drive = engine::rd::<f32>(trans + TRANS_FINAL_DRIVE_OFF);
                // v0.4.15: range box / splitter, one multiplier on the forward gear's ratio
                // (1.0 with the feature off, in low range with the split low, and in Reverse).
                let rs_mode = range::RS_MODE.load(Ordering::Relaxed);
                let rs_factor = if rs_mode != 0
                    && !HOOK_IS_REVERSE.load(Ordering::Relaxed)
                    && !HOOK_AUTO_MODE.load(Ordering::Relaxed)
                {
                    let first_fwd = HOOK_FIRST_FWD_IDX.load(Ordering::Relaxed).clamp(0, max_idx);
                    let top = HOOK_TOP_GEAR.load(Ordering::Relaxed).clamp(1, 8);
                    let top_idx = (first_fwd + top - 1).clamp(first_fwd, max_idx);
                    let r_first = engine::rd::<f32>(ratios_ptr + (first_fwd as usize) * 4);
                    let r_top = engine::rd::<f32>(ratios_ptr + (top_idx as usize) * 4);
                    range::ratio_factor(
                        r_first,
                        r_top,
                        top_idx - first_fwd + 1,
                        rs_mode,
                        range::RS_HIGH.load(Ordering::Relaxed),
                        range::RS_SPLIT_HIGH.load(Ordering::Relaxed),
                    )
                } else {
                    1.0
                };
                let eff = ratio * final_drive * rs_factor;
                if eff.is_finite() && eff.abs() > 1e-4 {
                    engine::wr::<f32>(trans + TRANS_EFF_RATIO_OFF, eff);
                }
            }

            // Preserve `CEngine::omega` floor during an active Clutch-Drop / N->1st / Burnout
            // Launch Bite window so GTA VI never collapses revs to 0 RPM on engagement!
            let launch_until = HOOK_LAUNCH_UNTIL_MS.load(Ordering::Acquire);
            if launch_until > 0 {
                let now_ms = sys::now_ms();
                let launch_start = HOOK_LAUNCH_START_MS.load(Ordering::Relaxed);
                let elapsed = now_ms.saturating_sub(launch_start);
                if now_ms >= launch_until || (elapsed >= 80 && eff_throttle.abs() < 0.08) {
                    HOOK_LAUNCH_UNTIL_MS.store(0, Ordering::Release);
                    HOOK_LAUNCH_DIR.store(0, Ordering::Relaxed);
                } else {
                    let c_eng = HOOK_CENGINE_PTR.load(Ordering::Acquire);
                    if plausible(c_eng) {
                        let cur_omega = engine::rd::<f32>(c_eng + CENGINE_OMEGA_OFF);
                        let eng_max = engine::rd::<f32>(c_eng + CENGINE_MAX_OMEGA_OFF);
                        let eng_idle_raw = engine::rd::<f32>(c_eng + CENGINE_IDLE_OMEGA_OFF);
                        if let Some((eff_idle, eff_max)) =
                            resolve_engine_omega_bounds(eng_idle_raw, eng_max, idle_omega, max_omega)
                        {
                            let total_ms = launch_until.saturating_sub(launch_start).max(1);
                            let rem_frac = (launch_until.saturating_sub(now_ms) as f32
                                / total_ms as f32)
                                .clamp(0.0, 1.0);
                            let launch_rev = f32::from_bits(
                                HOOK_LAUNCH_REV_RATIO_BITS.load(Ordering::Relaxed),
                            );
                            let floor = compute_launch_omega_floor(
                                eff_idle,
                                eff_max,
                                launch_rev,
                                rem_frac,
                            );
                            if cur_omega.is_finite() && cur_omega < floor {
                                engine::wr::<f32>(c_eng + CENGINE_OMEGA_OFF, floor);
                            }
                        }
                    }
                }
            }
        }

        // v0.4.10: engine load for the roll-coal smoke (reads only).
        update_smoke_load(trans, mode, eff_throttle, idle_omega, max_omega, now_ms);

        // v0.4.19: Jake (compression) brake, applied every physics frame.
        jake_brake_step(mode, throttle_in, handbrake, idle_omega, max_omega, now_ms);

        // Publish live 60 Hz RPM & speed and push silky-smooth tachometer updates to Scaleform.
        publish_live_hud_from_physics(now_ms, idle_omega, max_omega);
    }
}

/// Synchronous detour on `VehicleControl_SetChannel` (`0x0529_9A50`).
///
/// Intercepts GTA VI's own local-player throttle/brake writes on the player's active vehicle
/// BEFORE they ever land in `VehicleControlComponent`:
/// - In Reverse (`R`), eliminates GTA VI's arcade "W while reversing = hit brakes" writes on
///   every single physics/input frame (zero brake-fighting!).
/// - In Neutral (`N`) / Clutch, guarantees `KEY_THROTTLE` drops immediately to `0.0` when
///   W/RT is released and never latches at `1.0`.
/// Non-player vehicles and normal forward driving pass straight through untouched.
extern "C" fn hooked_set_channel(
    ctrl: usize,
    key: u64,
    pair: *const [u32; 2],
    flags: i32,
    ttl_ms: i32,
) -> i64 {
    type SetChanFn = extern "C" fn(usize, u64, *const [u32; 2], i32, i32) -> i64;
    let tramp = ORIG_SET_CHAN.load(Ordering::Acquire);
    if tramp == 0 {
        return 0;
    }
    // SAFETY: `ORIG_SET_CHAN` was populated by `detour_prologue` before patching `SET_CHAN_RVA`.
    let orig: SetChanFn = unsafe { core::mem::transmute(tramp) };

    let target_ctrl = TARGET_CTRL_PTR.load(Ordering::Acquire);
    let ctrl_mode = HOOK_CTRL_MODE.load(Ordering::Acquire);

    if target_ctrl != 0 && ctrl == target_ctrl && ctrl_mode != CTRL_OVERRIDE_OFF && !pair.is_null() {
        // SAFETY: `pair` is the caller's `[u32; 2]` value pair passed to `VehicleControl_SetChannel`.
        let orig_pair = unsafe { *pair };
        let orig_val = f32::from_bits(orig_pair[0]);
        let cmd_throttle = f32::from_bits(HOOK_CMD_THROTTLE.load(Ordering::Relaxed));
        let cmd_brake = f32::from_bits(HOOK_CMD_BRAKE.load(Ordering::Relaxed));
        if let Some((new_val, new_flags, new_ttl)) = resolve_set_channel_override(
            ctrl_mode,
            key,
            orig_val,
            flags,
            ttl_ms,
            cmd_throttle,
            cmd_brake,
        ) {
            let patched = [new_val.to_bits(), 0u32];
            return orig(ctrl, key, &patched, new_flags, new_ttl);
        }
    }

    orig(ctrl, key, pair, flags, ttl_ms)
}

fn install_control_hook() -> core::result::Result<&'static str, &'static str> {
    if CTRL_HOOK_INSTALLED.load(Ordering::Acquire) {
        return Ok("already_patched");
    }
    if !vehicle_control_verified() {
        return Err("vehicle control signatures did not match GTA VI 1.0.2.1");
    }
    let base = hooks::game_base();
    let size = hooks::game_size();
    if base == 0 || size == 0 {
        return Err("game image base unavailable");
    }
    // SAFETY: `SET_CHAN_SIG` is 16 bytes of position-independent prologue verified against 1.0.2.1.
    match unsafe {
        hooks::detour_prologue(
            base,
            size,
            SET_CHAN_RVA,
            SET_CHAN_SIG,
            hooked_set_channel as *const c_void,
            Some(&ORIG_SET_CHAN),
        )
    } {
        Ok(Some(_)) => {
            CTRL_HOOK_INSTALLED.store(true, Ordering::Release);
            Ok("installed")
        }
        Ok(None) => Ok("already_patched_external"),
        Err(_) => Err("detour_prologue failed at 0x0529_9A50"),
    }
}

fn uninstall_control_hook() {
    HOOK_CTRL_MODE.store(CTRL_OVERRIDE_OFF, Ordering::Release);
    TARGET_CTRL_PTR.store(0, Ordering::Release);

    if !CTRL_HOOK_INSTALLED.swap(false, Ordering::AcqRel) {
        return;
    }
    let base = hooks::game_base();
    let size = hooks::game_size();
    if base == 0 || size == 0 {
        return;
    }
    let site_addr = base + SET_CHAN_RVA as usize;
    if !readable(site_addr, SET_CHAN_SIG.len()) {
        return;
    }
    // SAFETY: restoring the exact original 16-byte prologue of `VehicleControl_SetChannel`.
    unsafe {
        let mut live = [0u8; 16];
        core::ptr::copy_nonoverlapping(site_addr as *const u8, live.as_mut_ptr(), 16);
        if live != SET_CHAN_SIG && (live[0] == 0xFF || live[0] == 0xE9) {
            let _ = hooks::patch_bytes(base, size, SET_CHAN_RVA, SET_CHAN_SIG, &live, false);
        }
    }
}

fn install_gearbox_hook() -> core::result::Result<HookStatus, &'static str> {
    if HOOK_INSTALLED.load(Ordering::Acquire) {
        return Ok(HookStatus::AlreadyPatched);
    }
    if !transmission_verified() {
        return Err("transmission signatures did not match GTA VI 1.0.2.1");
    }
    let base = hooks::game_base();
    let size = hooks::game_size();
    if base == 0 || size == 0 {
        return Err("game image base unavailable");
    }
    let site = CallSite {
        call_rva: TRANS_UPDATE_CALL_RVA,
        original_rva: TRANS_UPDATE_ORIG_RVA,
        replacement: hooked_transmission_update as *const c_void,
    };
    // SAFETY: `TRANS_UPDATE_CALL_RVA` and `TRANS_UPDATE_ORIG_RVA` were verified against the
    // 1.0.2.1 binary; `redirect_with_tail_jumps` checks the stock 5-byte call before patching.
    match unsafe { hooks::redirect_with_tail_jumps(base, size, &[site], &[]) } {
        Ok(status) => {
            HOOK_INSTALLED.store(true, Ordering::Release);
            Ok(status)
        }
        Err(_) => Err("redirect_with_tail_jumps failed at 0x0519_8B80"),
    }
}

/// v0.4.8: the engine sound's throttle. Free-revving the player's car (Neutral / clutch in, engine
/// running): the driver's throttle; otherwise exactly what the game would read.
extern "C" fn hooked_audio_throttle(ctrl: usize) -> f32 {
    // SAFETY: `GET_THROTTLE_SIG` verified before the call sites were redirected.
    let orig: extern "C" fn(usize) -> f32 = unsafe { core::mem::transmute(game_addr(GET_THROTTLE_RVA)) };
    let real = orig(ctrl);
    let free_rev = ctrl != 0
        && ctrl == TARGET_CTRL_PTR.load(Ordering::Acquire)
        && HOOK_MODE.load(Ordering::Acquire) == HOOK_MODE_DISENGAGED
        && HOOK_FREE_REV_ACTIVE.load(Ordering::Acquire);
    if !free_rev {
        return real;
    }
    let t = audio_free_rev_throttle(real, f32::from_bits(HOOK_FREE_REV_THROTTLE_BITS.load(Ordering::Relaxed)));
    if t > 0.0 {
        HOOK_AUDIO_THROTTLE_PEAK_BITS.fetch_max(t.to_bits(), Ordering::Relaxed);
    }
    t
}

/// v0.4.10: the smoke value the exhaust effects get for this control instead of `real`, or `None`
/// to leave the game's read alone. Free-revving (Neutral / clutch-in): the driver's free-rev
/// throttle, as in 0.4.9 (both modes). In gear with "Load-based": the smoothed engine-load smoke
/// the gearbox hook publishes. Off, other cars, or no fresh load: the game's own value.
fn roll_coal_smoke(ctrl: usize, real: f32) -> Option<f32> {
    if ctrl == 0 || ctrl != TARGET_CTRL_PTR.load(Ordering::Acquire) {
        return None;
    }
    let roll = ROLL_COAL_MODE.load(Ordering::Relaxed);
    if roll == ROLL_COAL_OFF {
        return None;
    }
    let intensity = SMOKE_INTENSITY_PCT.load(Ordering::Relaxed) as f32 / 100.0;
    match HOOK_MODE.load(Ordering::Acquire) {
        HOOK_MODE_DISENGAGED if HOOK_FREE_REV_ACTIVE.load(Ordering::Acquire) => {
            let t = audio_free_rev_throttle(real, f32::from_bits(HOOK_FREE_REV_THROTTLE_BITS.load(Ordering::Relaxed)));
            Some((t * intensity).clamp(0.0, 1.0))
        }
        HOOK_MODE_LOCKED_GEAR | HOOK_MODE_AUTO_RANGE if roll == ROLL_COAL_LOAD => {
            let at = SMOKE_LOAD_MS.load(Ordering::Acquire);
            if at == 0 || sys::now_ms().saturating_sub(at) > SMOKE_LOAD_FRESH_MS {
                return None;
            }
            let v = f32::from_bits(SMOKE_OUT_BITS.load(Ordering::Relaxed));
            Some(if v.is_finite() { v.clamp(0.0, 1.0) } else { 0.0 })
        }
        _ => None,
    }
}

/// v0.4.9/v0.4.10: the exhaust effects' throttle (roll coal). Only these four reads change; the
/// `KEY_THROTTLE` channel and every other reader (physics, AI, audio outside free-rev) are untouched.
extern "C" fn hooked_exhaust_fx_throttle(ctrl: usize) -> f32 {
    // SAFETY: `GET_THROTTLE_SIG` verified before the call sites were redirected.
    let orig: extern "C" fn(usize) -> f32 = unsafe { core::mem::transmute(game_addr(GET_THROTTLE_RVA)) };
    let real = orig(ctrl);
    if ctrl != 0 && ctrl == TARGET_CTRL_PTR.load(Ordering::Acquire) {
        HOOK_EXHAUST_FX_READS.fetch_add(1, Ordering::Relaxed);
        SMOKE_LOG_READS.fetch_add(1, Ordering::Relaxed);
        SMOKE_DBG_FX_REAL_BITS.store(real.to_bits(), Ordering::Relaxed);
    }
    let Some(t) = roll_coal_smoke(ctrl, real) else {
        return real;
    };
    if t > 0.0 {
        HOOK_EXHAUST_FX_THROTTLE_PEAK_BITS.fetch_max(t.to_bits(), Ordering::Relaxed);
    }
    t
}

/// v0.4.9/v0.4.10: the slip rule's transmission lookup. While the roll-coal smoke value is high
/// (free-rev or, load-based, a hard pull in gear), the stand-in (clutch slipping), so effects that
/// only smoke on a slipping clutch fire too; otherwise the game's own component.
extern "C" fn hooked_exhaust_trans_lookup(id: u32) -> usize {
    // SAFETY: the call-site signatures (`EXHAUST_TRANS_SIGS`) were verified before redirecting;
    // they encode both targets.
    let get_trans: extern "C" fn(u32) -> usize = unsafe { core::mem::transmute(game_addr(GET_TRANS_COMP_RVA)) };
    let get_ctrl: extern "C" fn(u32) -> usize = unsafe { core::mem::transmute(game_addr(GET_CTRL_RVA)) };
    let real = get_trans(id);
    if real != 0 && roll_coal_smoke(get_ctrl(id), 0.0).is_some_and(|v| v >= ROLL_COAL_MIN_THROTTLE) {
        HOOK_EXHAUST_SLIP_READS.fetch_add(1, Ordering::Relaxed);
        SMOKE_LOG_SLIP.fetch_add(1, Ordering::Relaxed);
        return &SLIP_STAND_IN as *const SlipStandIn as usize;
    }
    real
}

/// v0.4.10 pure: engine load 0..1 from what the car is doing. `throttle` is what the gearbox got
/// (the real throttle), `rpm_norm` the rev ratio (idle 0, redline 1), `gear` 1..=`top_gear`
/// (reverse counts as 1st), `demand` the measured forward acceleration plus g * slope (m/s^2).
/// load = throttle * clamp01(0.45 * revs * gear + 0.45 * demand / LOAD_ACCEL_REF + 0.2 * throttle),
/// with revs = 0.35 + 0.65 * rpm_norm and gear = 1.0 in 1st down to 0.7 in top.
fn engine_load(throttle: f32, rpm_norm: f32, gear: i32, top_gear: i32, demand: f32) -> f32 {
    let fin = |v: f32| if v.is_finite() { v } else { 0.0 };
    let t = fin(throttle).abs().clamp(0.0, 1.0);
    if t <= 0.0 {
        return 0.0;
    }
    let r = fin(rpm_norm).clamp(0.0, 1.0);
    let top = top_gear.max(1);
    let g = gear.clamp(1, top);
    let gear_f = if top > 1 { 1.0 - 0.3 * (g - 1) as f32 / (top - 1) as f32 } else { 1.0 };
    let revs = (0.35 + 0.65 * r) * gear_f;
    let d = (fin(demand) / LOAD_ACCEL_REF).clamp(0.0, 1.0);
    t * (0.45 * revs + 0.45 * d + 0.2 * t).clamp(0.0, 1.0)
}

/// v0.4.10 pure: smoke value for a load: nothing below `LOAD_SMOKE_FLOOR`, then linear, times the
/// intensity, clamped to the effect's 0..1 evolution.
fn load_to_smoke(load: f32, intensity: f32) -> f32 {
    let l = if load.is_finite() { load.clamp(0.0, 1.0) } else { 0.0 };
    let i = if intensity.is_finite() { intensity.max(0.0) } else { 1.0 };
    (((l - LOAD_SMOKE_FLOOR) / (1.0 - LOAD_SMOKE_FLOOR)).max(0.0) * i).clamp(0.0, 1.0)
}

/// v0.4.10: one physics step of the engine-load estimate for the player's car (gearbox hook, after
/// the game's `CTransmission::Update`). Reads only; publishes the load and the smoothed smoke.
fn update_smoke_load(trans: usize, mode: u8, eff_throttle: f32, idle_omega: f32, max_omega: f32, now_ms: u64) {
    SMOKE_LOAD_MS.store(now_ms, Ordering::Release);
    // Sample the speed at most every 25 ms: the hook runs several physics sub-steps inside one
    // millisecond tick, where a speed derivative would divide by zero.
    let (fwd_speed, fwd_z) = read_live_veh_motion();
    let last_ms = SMOKE_SAMPLE_MS.load(Ordering::Relaxed);
    let since = now_ms.saturating_sub(last_ms);
    let mut accel = f32::from_bits(SMOKE_ACCEL_BITS.load(Ordering::Relaxed));
    if !accel.is_finite() {
        accel = 0.0;
    }
    // `dt` > 0 only on a sample step; smoothing below also steps only then.
    let mut dt = 0.0f32;
    if last_ms == 0 || since > 300 {
        SMOKE_SAMPLE_MS.store(now_ms, Ordering::Relaxed);
        SMOKE_PREV_SPEED_BITS.store(fwd_speed.to_bits(), Ordering::Relaxed);
        accel = 0.0;
    } else if since >= 25 {
        dt = since as f32 / 1000.0;
        SMOKE_SAMPLE_MS.store(now_ms, Ordering::Relaxed);
        let prev_speed = f32::from_bits(SMOKE_PREV_SPEED_BITS.swap(fwd_speed.to_bits(), Ordering::Relaxed));
        if prev_speed.is_finite() && fwd_speed.is_finite() {
            let raw = ((fwd_speed - prev_speed) / dt).clamp(-30.0, 30.0);
            accel += (raw - accel) * (dt / (LOAD_ACCEL_TAU_S + dt));
        }
    }
    SMOKE_ACCEL_BITS.store(accel.to_bits(), Ordering::Relaxed);

    let c_eng = HOOK_CENGINE_PTR.load(Ordering::Acquire);
    let rpm_norm = if plausible(c_eng) {
        // SAFETY: `c_eng` is the player's live `CEngine` published by the gearbox hook.
        let (cur, eng_max, eng_idle) = unsafe {
            (
                engine::rd::<f32>(c_eng + CENGINE_OMEGA_OFF),
                engine::rd::<f32>(c_eng + CENGINE_MAX_OMEGA_OFF),
                engine::rd::<f32>(c_eng + CENGINE_IDLE_OMEGA_OFF),
            )
        };
        resolve_engine_omega_bounds(eng_idle, eng_max, idle_omega, max_omega)
            .map(|(lo, hi)| ((cur - lo) / (hi - lo)).clamp(0.0, 1.0))
            .unwrap_or(0.0)
    } else {
        0.0
    };
    // SAFETY: `trans` is the live `CTransmission*` the game just updated.
    let (cur_idx, first_fwd, rev_idx, num, clutch) = unsafe {
        (
            engine::rd::<i32>(trans + TRANS_CURRENT_GEAR_OFF),
            engine::rd::<i32>(trans + TRANS_FIRST_FWD_IDX_OFF),
            engine::rd::<i32>(trans + TRANS_REV_GEAR_IDX_OFF),
            engine::rd::<i32>(trans + TRANS_NUM_GEARS_OFF),
            engine::rd::<f32>(trans + TRANS_CLUTCH_OFF),
        )
    };
    let reverse = rev_idx >= 0 && cur_idx == rev_idx;
    let gear = if reverse { 1 } else { cur_idx - first_fwd + 1 };
    let top_gear = (num - first_fwd).max(1);
    let dir = if reverse { -1.0 } else { 1.0 };
    let grade = 9.81 * fwd_z * dir;
    let demand = accel * dir + grade;

    let load = if mode == HOOK_MODE_DISENGAGED {
        if HOOK_FREE_REV_ACTIVE.load(Ordering::Acquire) {
            f32::from_bits(HOOK_FREE_REV_THROTTLE_BITS.load(Ordering::Relaxed)).clamp(0.0, 1.0)
        } else {
            0.0
        }
    } else {
        engine_load(eff_throttle, rpm_norm, gear, top_gear, demand)
    };
    if load > 0.0 && mode == HOOK_MODE_DISENGAGED {
        HOOK_LOAD_PEAK_BITS.fetch_max(load.to_bits(), Ordering::Relaxed);
    }
    let intensity = SMOKE_INTENSITY_PCT.load(Ordering::Relaxed) as f32 / 100.0;
    let target = if mode == HOOK_MODE_DISENGAGED { 0.0 } else { load_to_smoke(load, intensity) };
    let prev = f32::from_bits(SMOKE_OUT_BITS.load(Ordering::Relaxed));
    let prev = if prev.is_finite() { prev } else { 0.0 };
    let out = if last_ms == 0 || since > 300 {
        target
    } else if dt <= 0.0 {
        // Between samples: a lift-off still clears at once, otherwise hold.
        if target <= 0.0 && prev < 0.01 { 0.0 } else { prev }
    } else {
        let tau = if target > prev { SMOKE_RISE_TAU_S } else { SMOKE_FALL_TAU_S };
        let v = prev + (target - prev) * (dt / (tau + dt));
        if target <= 0.0 && v < 0.01 { 0.0 } else { v }
    };
    SMOKE_OUT_BITS.store(out.to_bits(), Ordering::Relaxed);
    SMOKE_LOAD_BITS.store(load.to_bits(), Ordering::Relaxed);
    SMOKE_DBG_THROTTLE_BITS.store(eff_throttle.to_bits(), Ordering::Relaxed);
    SMOKE_DBG_RPM_BITS.store(rpm_norm.to_bits(), Ordering::Relaxed);
    SMOKE_DBG_GEAR.store(if mode == HOOK_MODE_DISENGAGED { 0 } else if reverse { -1 } else { gear }, Ordering::Relaxed);
    SMOKE_DBG_GRADE_BITS.store(grade.to_bits(), Ordering::Relaxed);
    SMOKE_DBG_CLUTCH_BITS.store(clutch.to_bits(), Ordering::Relaxed);
}

/// Pure: what the engine sound hears while free-revving: the game's value or the driver's
/// free-rev throttle, whichever is higher.
fn audio_free_rev_throttle(game: f32, free_rev: f32) -> f32 {
    let g = if game.is_finite() { game } else { 0.0 };
    let f = if free_rev.is_finite() { free_rev.clamp(0.0, 1.0) } else { 0.0 };
    g.max(f)
}

fn audio_verified() -> bool {
    static STATE: AtomicU8 = AtomicU8::new(0);
    match STATE.load(Ordering::Relaxed) {
        1 => true,
        2 => false,
        _ => {
            let ok = sig_matches(GET_THROTTLE_RVA, GET_THROTTLE_SIG)
                && sig_matches(AUDIO_SNAPSHOT_SIG_RVA, AUDIO_SNAPSHOT_SIG);
            STATE.store(if ok { 1 } else { 2 }, Ordering::Relaxed);
            ok
        }
    }
}

fn exhaust_fx_verified() -> bool {
    static STATE: AtomicU8 = AtomicU8::new(0);
    match STATE.load(Ordering::Relaxed) {
        1 => true,
        2 => false,
        _ => {
            let ok = sig_matches(GET_THROTTLE_RVA, GET_THROTTLE_SIG)
                && EXHAUST_THROTTLE_CALL_RVAS
                    .iter()
                    .zip(EXHAUST_THROTTLE_SIGS.iter())
                    .all(|(rva, sig)| sig_matches(rva - 10, sig))
                && EXHAUST_TRANS_CALL_RVAS
                    .iter()
                    .zip(EXHAUST_TRANS_SIGS.iter())
                    .all(|(rva, sig)| sig_matches(rva - 2, sig));
            STATE.store(if ok { 1 } else { 2 }, Ordering::Relaxed);
            ok
        }
    }
}

fn install_exhaust_fx_hook() -> core::result::Result<HookStatus, &'static str> {
    if EXHAUST_FX_HOOK_INSTALLED.load(Ordering::Acquire) {
        return Ok(HookStatus::AlreadyPatched);
    }
    if !exhaust_fx_verified() {
        return Err("exhaust effect signatures did not match GTA VI 1.0.2.1");
    }
    let base = hooks::game_base();
    let size = hooks::game_size();
    if base == 0 || size == 0 {
        return Err("game image base unavailable");
    }
    let t = EXHAUST_THROTTLE_CALL_RVAS.map(|rva| CallSite {
        call_rva: rva,
        original_rva: GET_THROTTLE_RVA,
        replacement: hooked_exhaust_fx_throttle as *const c_void,
    });
    let c = EXHAUST_TRANS_CALL_RVAS.map(|rva| CallSite {
        call_rva: rva,
        original_rva: GET_TRANS_COMP_RVA,
        replacement: hooked_exhaust_trans_lookup as *const c_void,
    });
    let sites = [t[0], t[1], t[2], t[3], c[0], c[1]];
    // SAFETY: every site verified (`exhaust_fx_verified`); `redirect_with_tail_jumps` checks each
    // stock 5-byte call again before patching any of them.
    match unsafe { hooks::redirect_with_tail_jumps(base, size, &sites, &[]) } {
        Ok(HookStatus::Installed) => {
            EXHAUST_FX_HOOK_INSTALLED.store(true, Ordering::Release);
            Ok(HookStatus::Installed)
        }
        // Another mod already redirected the exhaust throttle: leave it alone.
        Ok(HookStatus::AlreadyPatched) => Ok(HookStatus::AlreadyPatched),
        Err(_) => Err("redirect_with_tail_jumps failed at 0x0039_66C6"),
    }
}

fn uninstall_exhaust_fx_hook() {
    if !EXHAUST_FX_HOOK_INSTALLED.swap(false, Ordering::AcqRel) {
        return;
    }
    let base = hooks::game_base();
    let size = hooks::game_size();
    if base == 0 || size == 0 {
        return;
    }
    let sites = EXHAUST_THROTTLE_CALL_RVAS
        .iter()
        .zip(EXHAUST_THROTTLE_CALL_ORIG.iter())
        .chain(EXHAUST_TRANS_CALL_RVAS.iter().zip(EXHAUST_TRANS_CALL_ORIG.iter()));
    for (rva, orig) in sites {
        let site_addr = base + *rva as usize;
        if !readable(site_addr, 5) {
            continue;
        }
        // SAFETY: restoring the exact original call at a verified exhaust-effect call site.
        unsafe {
            let mut live = [0u8; 5];
            core::ptr::copy_nonoverlapping(site_addr as *const u8, live.as_mut_ptr(), 5);
            if live != *orig && live[0] == 0xE8 {
                let _ = hooks::patch_bytes(base, size, *rva, orig, &live, false);
            }
        }
    }
}

fn exhaust_event_verified() -> bool {
    static STATE: AtomicU8 = AtomicU8::new(0);
    match STATE.load(Ordering::Relaxed) {
        1 => true,
        2 => false,
        _ => {
            let ok = sig_matches(EXHAUST_EVENT_RVA, EXHAUST_EVENT_SIG);
            STATE.store(if ok { 1 } else { 2 }, Ordering::Relaxed);
            ok
        }
    }
}

fn install_audio_throttle_hook() -> core::result::Result<HookStatus, &'static str> {
    if AUDIO_HOOK_INSTALLED.load(Ordering::Acquire) {
        return Ok(HookStatus::AlreadyPatched);
    }
    if !audio_verified() {
        return Err("engine audio signatures did not match GTA VI 1.0.2.1");
    }
    let base = hooks::game_base();
    let size = hooks::game_size();
    if base == 0 || size == 0 {
        return Err("game image base unavailable");
    }
    let sites = AUDIO_THROTTLE_CALL_RVAS.map(|rva| CallSite {
        call_rva: rva,
        original_rva: GET_THROTTLE_RVA,
        replacement: hooked_audio_throttle as *const c_void,
    });
    // SAFETY: both sites verified (`AUDIO_SNAPSHOT_SIG`); `redirect_with_tail_jumps` checks each
    // stock 5-byte call again before patching.
    match unsafe { hooks::redirect_with_tail_jumps(base, size, &sites, &[]) } {
        Ok(HookStatus::Installed) => {
            AUDIO_HOOK_INSTALLED.store(true, Ordering::Release);
            Ok(HookStatus::Installed)
        }
        // Another mod already redirected the engine sound's throttle: leave it alone.
        Ok(HookStatus::AlreadyPatched) => Ok(HookStatus::AlreadyPatched),
        Err(_) => Err("redirect_with_tail_jumps failed at 0x0083_E959"),
    }
}

fn uninstall_audio_throttle_hook() {
    if !AUDIO_HOOK_INSTALLED.swap(false, Ordering::AcqRel) {
        return;
    }
    let base = hooks::game_base();
    let size = hooks::game_size();
    if base == 0 || size == 0 {
        return;
    }
    for (rva, orig) in AUDIO_THROTTLE_CALL_RVAS.iter().zip(AUDIO_THROTTLE_CALL_ORIG.iter()) {
        let site_addr = base + *rva as usize;
        if !readable(site_addr, 5) {
            continue;
        }
        // SAFETY: restoring the exact original `call GetThrottle` at a verified audio call site.
        unsafe {
            let mut live = [0u8; 5];
            core::ptr::copy_nonoverlapping(site_addr as *const u8, live.as_mut_ptr(), 5);
            if live != *orig && live[0] == 0xE8 {
                let _ = hooks::patch_bytes(base, size, *rva, orig, &live, false);
            }
        }
    }
}

/// Plays the game's exhaust backfire on `veh_ptr` (the game's own event entry, see
/// [`EXHAUST_EVENT_RVA`]). Game thread only.
fn trigger_exhaust_backfire(veh_ptr: usize) -> bool {
    if !exhaust_event_verified() || !plausible(veh_ptr) || !readable(veh_ptr + g_layout::entity::ID, 4) {
        return false;
    }
    // SAFETY: signature verified; the entry null-checks the vehicle, its audio entity and engine sound.
    unsafe {
        let f: extern "C" fn(usize, u32) = core::mem::transmute(game_addr(EXHAUST_EVENT_RVA));
        f(veh_ptr, JOAAT_BACKFIRE);
    }
    true
}

fn jake_audio_verified() -> bool {
    static STATE: AtomicU8 = AtomicU8::new(0);
    match STATE.load(Ordering::Relaxed) {
        1 => true,
        2 => false,
        _ => {
            let ok = sig_matches(AUDIO_ENTITY_FROM_ID_RVA, AUDIO_ENTITY_FROM_ID_SIG)
                && sig_matches(AUDIO_VEH_FROM_ENTITY_RVA, AUDIO_VEH_FROM_ENTITY_SIG)
                && sig_matches(AUD_ENGINE_PLAY_ONESHOT_RVA, AUD_ENGINE_PLAY_ONESHOT_SIG)
                && sig_matches(AUD_INIT_PARAMS_CTOR_RVA, AUD_INIT_PARAMS_CTOR_SIG)
                && sig_matches(AUD_INIT_PARAMS_DTOR_RVA, AUD_INIT_PARAMS_DTOR_SIG)
                && readable(game_addr(AUDIO_FRAME_RVA), 4);
            STATE.store(if ok { 1 } else { 2 }, Ordering::Relaxed);
            ok
        }
    }
}

fn plate_comp_verified() -> bool {
    static STATE: AtomicU8 = AtomicU8::new(0);
    match STATE.load(Ordering::Relaxed) {
        1 => true,
        2 => false,
        _ => {
            let ok = sig_matches(VEH_PLATE_COMP_RVA, VEH_PLATE_COMP_SIG);
            STATE.store(if ok { 1 } else { 2 }, Ordering::Relaxed);
            ok
        }
    }
}

/// v0.4.20: reads the vehicle's normalized license plate string from its customization component
/// (`VEH_PLATE_COMP_RVA(entity_id) + 0x508`), or `None` for plateless vehicles.
fn read_vehicle_plate(veh_ptr: usize) -> Option<String> {
    if !plate_comp_verified() || !plausible(veh_ptr) || !readable(veh_ptr + g_layout::entity::ID, 4) {
        return None;
    }
    // SAFETY: verified live vehicle entity and verified read-only component lookup.
    unsafe {
        let entity_id = engine::rd::<u32>(veh_ptr + g_layout::entity::ID);
        let lookup: extern "C" fn(u32) -> usize = core::mem::transmute(game_addr(VEH_PLATE_COMP_RVA));
        let comp = lookup(entity_id);
        if !plausible(comp) || !readable(comp + VEH_PLATE_TEXT_OFF, 8) {
            return None;
        }
        let raw = core::slice::from_raw_parts((comp + VEH_PLATE_TEXT_OFF) as *const u8, 8);
        range::normalize_plate(raw)
    }
}

/// v0.4.20: reads the vehicle-type text label hash at `CVehicleModelInfo + 0x120` (e.g.
/// `"Off-Road Vehicle"` `0xC1CB_CC50`, `"Pickup"` `0x0429_48DD`). Returns `0` if unavailable.
fn read_model_veh_type_label(model_hash: u64) -> u32 {
    if model_hash == 0 {
        return 0;
    }
    let mi = engine::archetype_ptr(model_hash);
    if !plausible(mi) || !readable(mi + range::VEH_TYPE_LABEL_OFF, 4) {
        return 0;
    }
    // SAFETY: `mi` is a live `CVehicleModelInfo` record checked readable.
    unsafe { engine::rd::<u32>(mi + range::VEH_TYPE_LABEL_OFF) }
}

/// 32-byte-aligned storage for the game's `audSoundInitParams` (`vmovaps` requires >= 16-byte
/// alignment in `AUD_INIT_PARAMS_CTOR_RVA`).
#[repr(C, align(32))]
struct AudSoundInitParams([u8; 0x3B0]);

/// v0.4.20: triggers a louder, layered backfire pulse on `veh_ptr` while the Jake brake is
/// active: passes a `+12 dB` `RequestedVolume` in `audSoundInitParams` and fires
/// [`JAKE_BACKFIRE_LAYERS`] overlapping one-shots past the 61-frame cooldown. Returns the number
/// of one-shots started (falls back to [`trigger_exhaust_backfire`] if audio sites don't match).
fn trigger_jake_backfire(veh_ptr: usize) -> u32 {
    if !plausible(veh_ptr) || !readable(veh_ptr + g_layout::entity::ID, 4) {
        return 0;
    }
    if !jake_audio_verified() {
        return u32::from(trigger_exhaust_backfire(veh_ptr));
    }
    // SAFETY: all 5 audio RVAs + `AUDIO_FRAME_RVA` matched their signatures; `AudSoundInitParams`
    // is 32-byte aligned and destroyed with the game's matching dtor after each call.
    unsafe {
        let entity_id = engine::rd::<u32>(veh_ptr + g_layout::entity::ID);
        let get_ent: extern "C" fn(u32) -> usize = core::mem::transmute(game_addr(AUDIO_ENTITY_FROM_ID_RVA));
        let get_veh_aud: extern "C" fn(usize) -> usize = core::mem::transmute(game_addr(AUDIO_VEH_FROM_ENTITY_RVA));
        let play: extern "C" fn(usize, u32, *mut u8) = core::mem::transmute(game_addr(AUD_ENGINE_PLAY_ONESHOT_RVA));
        let ctor: extern "C" fn(*mut u8) -> usize = core::mem::transmute(game_addr(AUD_INIT_PARAMS_CTOR_RVA));
        let dtor: extern "C" fn(*mut u8) = core::mem::transmute(game_addr(AUD_INIT_PARAMS_DTOR_RVA));

        let ent = get_ent(entity_id);
        let veh_aud = get_veh_aud(ent);
        if !plausible(veh_aud) || !readable(veh_aud + AUD_VEH_ENGINE_OFF, 8) {
            return 0;
        }
        let aud_eng = engine::rd::<usize>(veh_aud + AUD_VEH_ENGINE_OFF);
        if !plausible(aud_eng) || !readable(aud_eng + AUD_ENGINE_COOLDOWN_FRAME_OFF, 4) {
            return 0;
        }
        let frame = engine::rd::<u32>(game_addr(AUDIO_FRAME_RVA));
        let before = engine::rd::<u32>(aud_eng + AUD_ENGINE_ACTIVE_COUNT_OFF);
        let mut fired = 0u32;
        for _ in 0..JAKE_BACKFIRE_LAYERS {
            // Clear the 61-frame per-engine one-shot cooldown so layered pulses play cleanly.
            engine::wr::<u32>(aud_eng + AUD_ENGINE_COOLDOWN_FRAME_OFF, frame.wrapping_sub(0x40));
            let mut params = AudSoundInitParams([0u8; 0x3B0]);
            let p = params.0.as_mut_ptr();
            ctor(p);
            *(p.add(AUD_INIT_PARAMS_VOL_OFF) as *mut f32) = JAKE_BACKFIRE_GAIN_DB;
            play(aud_eng, JOAAT_BACKFIRE, p);
            dtor(p.add(AUD_INIT_PARAMS_DTOR_OFF));
            fired += 1;
        }
        let after = engine::rd::<u32>(aud_eng + AUD_ENGINE_ACTIVE_COUNT_OFF);
        if after > before {
            after - before
        } else {
            fired
        }
    }
}

/// v0.4.8 pure: lift-off pop while free-revving. Arms once the throttle reaches
/// [`POP_ARM_THROTTLE`] at [`POP_MIN_REV_RATIO`] revs or more, and fires (once) when it drops to
/// [`POP_LIFT_THROTTLE`] with the revs still that high, at most every [`POP_COOLDOWN_MS`].
fn lift_off_pop_step(
    armed: &mut bool,
    last_pop_ms: &mut u64,
    now_ms: u64,
    free_rev: bool,
    throttle: f32,
    rev_ratio: f32,
) -> bool {
    if !free_rev || !throttle.is_finite() || !rev_ratio.is_finite() {
        *armed = false;
        return false;
    }
    if throttle >= POP_ARM_THROTTLE && rev_ratio >= POP_MIN_REV_RATIO {
        *armed = true;
        return false;
    }
    if *armed && throttle <= POP_LIFT_THROTTLE {
        *armed = false;
        if rev_ratio >= POP_MIN_REV_RATIO
            && (*last_pop_ms == 0 || now_ms.saturating_sub(*last_pop_ms) >= POP_COOLDOWN_MS)
        {
            *last_pop_ms = now_ms;
            return true;
        }
    }
    false
}

fn uninstall_gearbox_hook() {
    HOOK_MODE.store(HOOK_MODE_OFF, Ordering::Release);
    HOOK_PREV_MODE.store(HOOK_MODE_OFF, Ordering::Release);
    HOOK_FREE_REV_ACTIVE.store(false, Ordering::Release);
    HOOK_FREE_REV_THROTTLE_BITS.store(0, Ordering::Release);
    HOOK_FREE_REV_OMEGA_BITS.store(0, Ordering::Release);
    HOOK_FREE_REV_LAST_MS.store(0, Ordering::Release);
    HOOK_FREE_REV_BOUNCE_MS.store(0, Ordering::Release);
    HOOK_CENGINE_PTR.store(0, Ordering::Release);
    TARGET_TRANS_PTR.store(0, Ordering::Release);
    TARGET_VEH_PTR.store(0, Ordering::Release);
    TARGET_VEH_SLOT.store(0, Ordering::Relaxed);
    reset_physics_ctrl_state();
    reset_launch_bite_atomics();

    if !HOOK_INSTALLED.swap(false, Ordering::AcqRel) {
        return;
    }
    let base = hooks::game_base();
    let size = hooks::game_size();
    if base == 0 || size == 0 {
        return;
    }
    let site_addr = base + TRANS_UPDATE_CALL_RVA as usize;
    if !readable(site_addr, 5) {
        return;
    }
    // SAFETY: restoring the exact original 5-byte `call 0x1451998f0` instruction at `0x0519_8B80`.
    unsafe {
        let mut live = [0u8; 5];
        core::ptr::copy_nonoverlapping(site_addr as *const u8, live.as_mut_ptr(), 5);
        if live != TRANS_UPDATE_CALL_ORIG_BYTES && live[0] == 0xE8 {
            let _ = hooks::patch_bytes(
                base,
                size,
                TRANS_UPDATE_CALL_RVA,
                &TRANS_UPDATE_CALL_ORIG_BYTES,
                &live,
                false,
            );
        }
    }
}

fn has_landing_gear(veh_ptr: usize) -> bool {
    if !landing_gear_verified() || !plausible(veh_ptr) || !readable(veh_ptr + g_layout::entity::ID, 4) {
        return false;
    }
    // SAFETY: `GET_LG_RVA` signature verified; `veh_ptr` is a live CVehicle.
    unsafe {
        let ecs_id = engine::rd::<u32>(veh_ptr + g_layout::entity::ID);
        let get_lg: extern "C" fn(u32) -> usize = core::mem::transmute(game_addr(GET_LG_RVA));
        plausible(get_lg(ecs_id))
    }
}

/// Returns the live `CTransmission*` (`VehicleTransmissionComponent + 0x10`) for `veh_ptr`.
fn get_vehicle_transmission(veh_ptr: usize) -> Option<usize> {
    if !transmission_verified() || !plausible(veh_ptr) || !readable(veh_ptr + g_layout::entity::ID, 4) {
        return None;
    }
    // SAFETY: `GET_TRANS_COMP_RVA` signature verified; `veh_ptr` is a live CVehicle.
    unsafe {
        let ecs_id = engine::rd::<u32>(veh_ptr + g_layout::entity::ID);
        let get_trans: extern "C" fn(u32) -> usize =
            core::mem::transmute(game_addr(GET_TRANS_COMP_RVA));
        let comp = get_trans(ecs_id);
        if !plausible(comp) {
            return None;
        }
        let trans = comp + TRANS_EMBED_OFF;
        if !readable(trans, 0x100) {
            return None;
        }
        Some(trans)
    }
}

#[derive(Clone, Copy)]
struct TransInfo {
    ptr: usize,
    num_gears: i32,
    top_gear: i8,
    rev_idx: i32,
    first_fwd_idx: i32,
    current_gear: i32,
    is_cvt: bool,
}

fn read_trans_info(veh_ptr: usize) -> Option<TransInfo> {
    let ptr = get_vehicle_transmission(veh_ptr)?;
    // SAFETY: `ptr` verified readable for 0x100 bytes.
    unsafe {
        let num_gears = engine::rd::<i32>(ptr + TRANS_NUM_GEARS_OFF);
        if !(2..=16).contains(&num_gears) {
            return None;
        }
        let rev_raw = engine::rd::<i32>(ptr + TRANS_REV_GEAR_IDX_OFF);
        let first_raw = engine::rd::<i32>(ptr + TRANS_FIRST_FWD_IDX_OFF);
        let current_gear = engine::rd::<i32>(ptr + TRANS_CURRENT_GEAR_OFF);
        let is_cvt = engine::rd::<u8>(ptr + TRANS_IS_CVT_OFF) != 0;

        let rev_idx = if rev_raw >= 0 && rev_raw < num_gears { rev_raw } else { 0 };
        let first_fwd_idx = if first_raw >= 1 && first_raw < num_gears { first_raw } else { 1 };
        let fwd_count = (num_gears - first_fwd_idx).clamp(1, 8) as i8;

        Some(TransInfo {
            ptr,
            num_gears,
            top_gear: fwd_count,
            rev_idx,
            first_fwd_idx,
            current_gear,
            is_cvt,
        })
    }
}

/// Restores a vehicle's `CTransmission` clamps back to full automatic range (`0..num_gears-1`)
/// and ensures clutch is re-enabled.
fn restore_transmission(trans: usize) {
    if !transmission_verified() || !plausible(trans) || !readable(trans, 0x100) {
        return;
    }
    // SAFETY: `SET_GEAR_CLAMP_RVA` verified; `trans` is a readable `CTransmission*`.
    unsafe {
        let set_clamp: extern "C" fn(usize, i32, i32) =
            core::mem::transmute(game_addr(SET_GEAR_CLAMP_RVA));
        set_clamp(trans, -1, 0);
        engine::wr::<f32>(trans + TRANS_CLUTCH_OFF, 1.0);
        engine::wr::<f32>(trans + TRANS_CLUTCH_TARGET_OFF, 1.0);
        engine::wr::<u8>(trans + TRANS_CLUTCH_SLIPPING_OFF, 0);
    }
}

#[derive(Clone, Copy)]
struct EngineRpmSample {
    c_eng: usize,
    rpm: f32,
    idle_rpm: f32,
    redline_rpm: f32,
    ratio: f32,
}

/// Reads the vehicle's live engine RPM, idle RPM, and redline directly from `CEngine`
/// (`VehicleEngineComponent + 0xF0` -> `+0x34`, `+0x74`, `+0x70`).
fn read_live_engine_rpm(veh_ptr: usize) -> Option<EngineRpmSample> {
    if !engine_comp_verified() || !plausible(veh_ptr) || !readable(veh_ptr + g_layout::entity::ID, 4) {
        return None;
    }
    // SAFETY: `GET_ENG_COMP_RVA` signature verified; every pointer checked with `plausible`/`readable`.
    unsafe {
        let ecs_id = engine::rd::<u32>(veh_ptr + g_layout::entity::ID);
        let get_eng: extern "C" fn(u32) -> usize =
            core::mem::transmute(game_addr(GET_ENG_COMP_RVA));
        let comp = get_eng(ecs_id);
        if !plausible(comp) || !readable(comp + ENG_COMP_CENGINE_OFF, 8) {
            return None;
        }
        let c_eng = engine::rd::<usize>(comp + ENG_COMP_CENGINE_OFF);
        if !plausible(c_eng) || !readable(c_eng, 0x80) {
            return None;
        }
        let omega = engine::rd::<f32>(c_eng + CENGINE_OMEGA_OFF);
        let eng_max = engine::rd::<f32>(c_eng + CENGINE_MAX_OMEGA_OFF);
        let eng_idle = engine::rd::<f32>(c_eng + CENGINE_IDLE_OMEGA_OFF);
        let trans_idle = f32::from_bits(HOOK_TRANS_IDLE_OMEGA_BITS.load(Ordering::Relaxed));
        let trans_max = f32::from_bits(HOOK_TRANS_MAX_OMEGA_BITS.load(Ordering::Relaxed));
        let prev_peak = f32::from_bits(HOOK_OBSERVED_PEAK_OMEGA_BITS.load(Ordering::Relaxed));
        let (eff_idle, _) = resolve_engine_omega_bounds(eng_idle, eng_max, trans_idle, trans_max)?;
        let (ratio, rpm, redline_rpm, next_peak) =
            compute_tach_telemetry(omega, eng_idle, eng_max, trans_idle, trans_max, prev_peak)?;
        if next_peak > prev_peak {
            HOOK_OBSERVED_PEAK_OMEGA_BITS.store(next_peak.to_bits(), Ordering::Relaxed);
        }
        let idle_rpm = (eff_idle * RAD_S_TO_RPM).clamp(300.0, redline_rpm * 0.5);
        Some(EngineRpmSample {
            c_eng,
            rpm,
            idle_rpm,
            redline_rpm,
            ratio,
        })
    }
}

/// Returns the live `VehicleControlComponent*` for `veh_ptr`.
fn get_vehicle_control(veh_ptr: usize) -> Option<usize> {
    if !vehicle_control_verified() || !plausible(veh_ptr) || !readable(veh_ptr + g_layout::entity::ID, 4) {
        return None;
    }
    // SAFETY: `GET_CTRL_RVA` signature verified; `veh_ptr` is a live CVehicle.
    unsafe {
        let ecs_id = engine::rd::<u32>(veh_ptr + g_layout::entity::ID);
        let get_ctrl: extern "C" fn(u32) -> usize = core::mem::transmute(game_addr(GET_CTRL_RVA));
        let ctrl = get_ctrl(ecs_id);
        if plausible(ctrl) {
            Some(ctrl)
        } else {
            None
        }
    }
}

fn set_vehicle_channels_ctrl(
    ctrl: usize,
    throttle: Option<f32>,
    brake: Option<f32>,
    ttl_ms: i32,
) -> bool {
    if !plausible(ctrl) || !vehicle_control_verified() {
        return false;
    }
    let fn_addr = {
        let tramp = ORIG_SET_CHAN.load(Ordering::Acquire);
        if tramp != 0 {
            tramp
        } else {
            game_addr(SET_CHAN_RVA)
        }
    };
    // SAFETY: `SET_CHAN_RVA` signature verified (or trampoline allocated by `detour_prologue`).
    unsafe {
        let set_chan: extern "C" fn(usize, u64, *const [u32; 2], i32, i32) -> i64 =
            core::mem::transmute(fn_addr);
        if let Some(t) = throttle {
            let pair = [t.clamp(-1.0, 1.0).to_bits(), 0u32];
            set_chan(ctrl, KEY_THROTTLE, &pair, 1, ttl_ms);
        }
        if let Some(b) = brake {
            let pair = [b.clamp(0.0, 1.0).to_bits(), 0u32];
            set_chan(ctrl, KEY_BRAKE, &pair, 1, ttl_ms);
        }
        true
    }
}

/// Overrides the vehicle's throttle and/or brake control channel using `flags = 1` (override bit)
/// and a short `ttl_ms` so it takes precedence over automatic drive input without lingering across
/// gear transitions. Calls the trampoline directly when our `VehicleControl_SetChannel` detour is
/// installed.
fn set_vehicle_channels(veh_ptr: usize, throttle: Option<f32>, brake: Option<f32>, ttl_ms: i32) -> bool {
    let Some(ctrl) = get_vehicle_control(veh_ptr) else {
        return false;
    };
    set_vehicle_channels_ctrl(ctrl, throttle, brake, ttl_ms)
}

fn clear_vehicle_channel_override_ctrl(ctrl: usize, throttle: f32, brake: f32) {
    if !plausible(ctrl) || !vehicle_control_verified() {
        return;
    }
    let fn_addr = {
        let tramp = ORIG_SET_CHAN.load(Ordering::Acquire);
        if tramp != 0 {
            tramp
        } else {
            game_addr(SET_CHAN_RVA)
        }
    };
    // SAFETY: `SET_CHAN_RVA` signature verified (or trampoline allocated by `detour_prologue`).
    unsafe {
        let set_chan: extern "C" fn(usize, u64, *const [u32; 2], i32, i32) -> i64 =
            core::mem::transmute(fn_addr);
        let t_pair = [throttle.clamp(-1.0, 1.0).to_bits(), 0u32];
        set_chan(ctrl, KEY_THROTTLE, &t_pair, 0, 1);
        let b_pair = [brake.clamp(0.0, 1.0).to_bits(), 0u32];
        set_chan(ctrl, KEY_BRAKE, &b_pair, 0, 1);
    }
}

/// Immediately clears any lingering override bit (`flags = 0, ttl = 1`) on `KEY_THROTTLE` and
/// `KEY_BRAKE` when returning from Neutral/Clutch/Reverse to normal in-gear `PassThrough`, so
/// longer disengaged TTLs never linger for even a single frame!
fn clear_vehicle_channel_override(veh_ptr: usize, throttle: f32, brake: f32) {
    let Some(ctrl) = get_vehicle_control(veh_ptr) else {
        return;
    };
    clear_vehicle_channel_override_ctrl(ctrl, throttle, brake);
}
fn publish_ctrl_override(mode: u8, throttle: f32, brake: f32) {
    HOOK_CMD_THROTTLE.store(throttle.clamp(-1.0, 1.0).to_bits(), Ordering::Relaxed);
    HOOK_CMD_BRAKE.store(brake.clamp(0.0, 1.0).to_bits(), Ordering::Relaxed);
    HOOK_CTRL_MODE.store(mode, Ordering::Release);
}

// ---------------------------------------------------------------------------
// Hardware gamepad & GTA VI control helpers
// ---------------------------------------------------------------------------

/// Checks whether a GTA VI control is active via pressed, just_pressed, normalized value, or
/// raw unbound value (`GET_CONTROL_UNBOUND_NORMAL`, which can still report raw input when a
/// conflicting gameplay action is suppressed). Primary controller shift/clutch detection uses
/// `viper::pad::read_game_pad` (hardware XInput + DualSense HID bus) so shifting ALWAYS fires
/// on frame 0 (0 ms delay) even while conflicting vehicle actions are disabled!
fn ctrl_active(g: &Game<'_>, c: Control) -> bool {
    controls::pressed(g, c)
        || controls::just_pressed(g, c)
        || controls::value(g, c) > 0.5
        || controls::raw_value(g, c).abs() > 0.5
}

// ---------------------------------------------------------------------------
// VIper Launcher Key Bindings TOML seeding
// ---------------------------------------------------------------------------

/// Seeds any missing manual-transmission `[keys]` entries into `mods/viper_manual_transmission.toml`
/// so VIper Launcher's Key Bindings tab displays `shift_up`, `shift_down`, `clutch`, and `neutral`
/// alongside `menu`. Never overwrites existing user bindings or `[mod]` settings.
///
/// Returns `Some(updated_toml)` when at least one missing key was added, or `None` if all four
/// keys are already present.
fn seed_missing_keybindings_toml(existing: &str) -> Option<String> {
    let (mut cfg, _) = Config::parse(existing);
    let mut changed = false;
    for (k, default_val) in [
        ("keys.shift_up", DEFAULT_KEY_SHIFT_UP),
        ("keys.shift_down", DEFAULT_KEY_SHIFT_DOWN),
        ("keys.clutch", DEFAULT_KEY_CLUTCH),
        ("keys.neutral", DEFAULT_KEY_NEUTRAL),
        ("keys.transmission_mode", DEFAULT_KEY_TRANS_MODE),
        ("keys.range", range::DEFAULT_KEY_RANGE),
        ("keys.splitter", range::DEFAULT_KEY_SPLITTER),
        ("keys.range_mode", range::DEFAULT_KEY_CYCLE),
    ] {
        if cfg.get(k).is_none() {
            cfg.set(k, default_val);
            changed = true;
        }
    }
    changed.then(|| cfg.to_toml())
}

/// The mod's settings as the runtime merges them: the embedded config, then
/// `mods\viper_manual_transmission.toml`, then `viper.toml` (later wins).
fn read_merged_config() -> Config {
    let (mut cfg, _) = Config::parse(core::str::from_utf8(link::config_text()).unwrap_or(""));
    let dir = sys::exe_dir();
    for name in ["mods\\viper_manual_transmission.toml", "viper.toml"] {
        if let Some(text) = sys::read_file(&sys::WidePath::join(&[&dir], name), 64 * 1024) {
            if let Ok(s) = core::str::from_utf8(&text) {
                let (file_cfg, _) = Config::parse(s);
                cfg.merge(file_cfg);
            }
        }
    }
    cfg
}

fn parent_wide_dir(dir: &[u16]) -> Option<Vec<u16>> {
    let mut len = dir.len();
    while len > 0 && (dir[len - 1] == b'\\' as u16 || dir[len - 1] == b'/' as u16) {
        len -= 1;
    }
    if len == 0 {
        return None;
    }
    let cut = dir[..len]
        .iter()
        .rposition(|&c| c == b'\\' as u16 || c == b'/' as u16)?;
    Some(dir[..=cut].to_vec())
}

fn seed_keybindings_in_dir(base_dir: &[u16]) {
    if base_dir.is_empty() {
        return;
    }
    let mods_dir = sys::WidePath::join(&[base_dir], "mods");
    if sys::file_attributes(&mods_dir).is_none() {
        return;
    }
    let toml_path = sys::WidePath::join(&[base_dir], "mods\\viper_manual_transmission.toml");
    let existing = sys::read_file(&toml_path, 64 * 1024)
        .and_then(|bytes| String::from_utf8(bytes).ok())
        .unwrap_or_default();
    if let Some(updated) = seed_missing_keybindings_toml(&existing) {
        let _ = sys::write_file_atomic(&toml_path, updated.as_bytes());
    }
}

/// Ensures `mods\viper_manual_transmission.toml` has `[keys]` entries for `shift_up`, `shift_down`,
/// `clutch`, and `neutral` so VIper Launcher's Key Bindings tab lists and rebinds all of them.
fn ensure_launcher_keybindings_seeded() {
    let dir = sys::exe_dir();
    if dir.is_empty() {
        return;
    }
    seed_keybindings_in_dir(&dir);
    // If running from a cached subfolder (e.g. `<game_dir>\.viper-rt-*\`), also seed `<game_dir>\mods\`
    // when the parent folder contains our DLL.
    if let Some(parent) = parent_wide_dir(&dir) {
        let parent_dll = sys::WidePath::join(&[&parent], "mods\\viper_manual_transmission.dll");
        if sys::file_attributes(&parent_dll).is_some() {
            seed_keybindings_in_dir(&parent);
        }
    }
}

// ---------------------------------------------------------------------------
// Configuration enums & vehicle metadata
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, PartialEq, Eq)]
#[cfg_attr(test, derive(Debug))]
enum ClutchMode {
    Auto = 0,
    Manual = 1,
}

impl ClutchMode {
    fn from_i64(v: i64) -> Self {
        if v == 1 { Self::Manual } else { Self::Auto }
    }
    fn toggle(self) -> Self {
        match self {
            Self::Auto => Self::Manual,
            Self::Manual => Self::Auto,
        }
    }
    fn label(self) -> &'static str {
        match self {
            Self::Auto => "Auto Clutch",
            Self::Manual => "Manual Clutch",
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum SpeedUnits {
    Mph = 0,
    Kmh = 1,
}

impl SpeedUnits {
    fn from_i64(v: i64) -> Self {
        if v == 1 { Self::Kmh } else { Self::Mph }
    }
    fn toggle(self) -> Self {
        match self {
            Self::Mph => Self::Kmh,
            Self::Kmh => Self::Mph,
        }
    }
    fn label(self) -> &'static str {
        match self {
            Self::Mph => "MPH",
            Self::Kmh => "KM/H",
        }
    }
    fn convert_mps(self, mps: f32) -> i32 {
        let scaled = match self {
            Self::Mph => mps * 2.236_936_3,
            Self::Kmh => mps * 3.6,
        };
        (scaled.max(0.0) + 0.5) as i32
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum ControllerPreset {
    Off = 0,
    LbRb = 1,
    DpadUpDown = 2,
    CircleSquare = 3,
}

impl ControllerPreset {
    fn from_i64(v: i64) -> Self {
        match v {
            1 => Self::LbRb,
            2 => Self::DpadUpDown,
            3 => Self::CircleSquare,
            _ => Self::Off,
        }
    }
    fn next(self) -> Self {
        match self {
            Self::Off => Self::CircleSquare,
            Self::CircleSquare => Self::LbRb,
            Self::LbRb => Self::DpadUpDown,
            Self::DpadUpDown => Self::Off,
        }
    }
    /// v0.4.2: PlayStation names with a PlayStation controller mod running, Xbox names otherwise.
    fn label(self, ps: bool) -> &'static str {
        match (self, ps) {
            (Self::Off, _) => "Off (Key Bindings Only)",
            (Self::CircleSquare, true) => "Circle (Up) · Square (Down)",
            (Self::CircleSquare, false) => "B (Up) · X (Down)",
            (Self::LbRb, true) => "L1 / R1",
            (Self::LbRb, false) => "LB / RB",
            (Self::DpadUpDown, _) => "D-Pad Up / Down",
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum ControllerClutch {
    Off = 0,
    LbL1 = 1,
    RbR1 = 2,
}

impl ControllerClutch {
    fn from_i64(v: i64) -> Self {
        match v {
            1 => Self::LbL1,
            2 => Self::RbR1,
            _ => Self::Off,
        }
    }
    fn next(self) -> Self {
        match self {
            Self::Off => Self::LbL1,
            Self::LbL1 => Self::RbR1,
            Self::RbR1 => Self::Off,
        }
    }
    /// v0.4.2: PlayStation names with a PlayStation controller mod running, Xbox names otherwise.
    fn label(self, ps: bool) -> &'static str {
        match (self, ps) {
            (Self::Off, _) => "Off",
            (Self::LbL1, true) => "L1 (Hold)",
            (Self::LbL1, false) => "LB (Hold)",
            (Self::RbR1, true) => "R1 (Hold)",
            (Self::RbR1, false) => "RB (Hold)",
        }
    }
}

/// v0.4.7: saved value of the removed L3 / LS clutch. L3 reaches the mod only as the horn
/// (nitrous) action, so an L3 clutch always fired nitrous too.
const LEGACY_CTRL_CLUTCH_L3: i64 = 3;

/// v0.4.7 pure: the clutch button for a saved `mt.ctrl_clutch`, and whether it was the removed L3
/// choice (moved to R1 once).
fn migrate_ctrl_clutch(stored: i64) -> (ControllerClutch, bool) {
    if stored == LEGACY_CTRL_CLUTCH_L3 {
        (ControllerClutch::RbR1, true)
    } else {
        (ControllerClutch::from_i64(stored), false)
    }
}

/// v0.4.19: Jake brake strength (off by default).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum JakeBrakeMode {
    Off = 0,
    Light = 1,
    Medium = 2,
    Strong = 3,
}

impl JakeBrakeMode {
    fn from_i64(v: i64) -> Self {
        match v {
            1 => Self::Light,
            2 => Self::Medium,
            3 => Self::Strong,
            _ => Self::Off,
        }
    }
    fn from_strength_i64(v: i64) -> Self {
        match v {
            1 => Self::Light,
            3 => Self::Strong,
            _ => Self::Medium,
        }
    }
    #[cfg(test)]
    fn next(self) -> Self {
        Self::from_i64((self as i64 + 1) % 4)
    }
    /// Cycles the active Jake brake strength (`Light -> Medium -> Strong -> Light`).
    fn next_strength(self) -> Self {
        match self {
            Self::Light => Self::Medium,
            Self::Medium => Self::Strong,
            _ => Self::Light,
        }
    }
    fn parse(s: &str) -> Option<Self> {
        Some(match s.trim().trim_matches('"').to_ascii_lowercase().as_str() {
            "off" | "false" | "0" => Self::Off,
            "light" | "1" => Self::Light,
            "medium" | "on" | "true" | "2" => Self::Medium,
            "strong" | "3" => Self::Strong,
            _ => return None,
        })
    }
    fn label(self) -> &'static str {
        match self {
            Self::Off => "Off",
            Self::Light => "Light",
            Self::Medium => "Medium",
            Self::Strong => "Strong",
        }
    }
    /// Deceleration (m/s^2) in 1st gear at the redline; less in taller gears and at lower revs.
    fn peak_decel(self) -> f32 {
        match self {
            Self::Off => 0.0,
            Self::Light => 1.6,
            Self::Medium => 2.6,
            Self::Strong => 3.8,
        }
    }
}

/// v0.4.20 Jake brake rev hysteresis: engages at or above [`JAKE_ON_REV`] (~30% revs) and stays
/// engaged until revs drop below [`JAKE_OFF_REV`] (~24% revs), preventing on/off flicker.
const JAKE_ON_REV: f32 = 0.30;
const JAKE_OFF_REV: f32 = 0.24;
/// ... and down to this forward speed (m/s, ~11 km/h); it never slows the car below it.
const JAKE_MIN_SPEED: f32 = 3.0;
/// Ramp-in after it engages (a real one comes in over a couple of engine cycles, no jolt).
const JAKE_RAMP_MS: u64 = 200;
/// v0.4.20 Jake brake sound: layered, volume-boosted exhaust backfire pulse cadence (ms).
const JAKE_POP_MS: u64 = 420;

/// v0.4.20 pure: whether the Jake brake works now (with rev hysteresis via `was_active`:
/// engages at >= [`JAKE_ON_REV`] and holds until < [`JAKE_OFF_REV`]).
#[allow(clippy::too_many_arguments)]
fn jake_eligible(
    mode: JakeBrakeMode,
    gear: i8,
    rev_norm: f32,
    fwd_speed: f32,
    throttle_in: f32,
    handbrake: bool,
    airborne: bool,
    stalled: bool,
    was_active: bool,
) -> bool {
    let min_rev = if was_active { JAKE_OFF_REV } else { JAKE_ON_REV };
    mode != JakeBrakeMode::Off
        && gear >= 1
        && throttle_in < 0.05
        && !handbrake
        && !airborne
        && !stalled
        && rev_norm.is_finite()
        && rev_norm >= min_rev
        && fwd_speed > JAKE_MIN_SPEED
}

/// v0.4.20 pure: the Jake brake's deceleration (m/s^2, `>= 0`). Only in a forward gear with the
/// clutch engaged (the caller's locked-gear mode), throttle released, no handbrake, wheels on the
/// ground, engine running, above [`JAKE_ON_REV`] (or [`JAKE_OFF_REV`] while already active) and
/// [`JAKE_MIN_SPEED`]. Stronger at high revs and in low gears, like the real thing.
#[allow(clippy::too_many_arguments)]
fn compute_jake_decel(
    mode: JakeBrakeMode,
    gear: i8,
    rev_norm: f32,
    fwd_speed: f32,
    throttle_in: f32,
    handbrake: bool,
    airborne: bool,
    stalled: bool,
    engaged_ms: u64,
    was_active: bool,
) -> f32 {
    if !jake_eligible(mode, gear, rev_norm, fwd_speed, throttle_in, handbrake, airborne, stalled, was_active) {
        return 0.0;
    }
    let x = ((rev_norm - JAKE_OFF_REV) / (1.0 - JAKE_OFF_REV)).clamp(0.0, 1.0);
    let rev_curve = 0.45 + 0.55 * x;
    let gear_mult = match gear {
        1 => 1.00,
        2 => 0.92,
        3 => 0.84,
        4 => 0.76,
        5 => 0.68,
        _ => 0.60,
    };
    let ramp = (engaged_ms as f32 / JAKE_RAMP_MS as f32).clamp(0.0, 1.0);
    mode.peak_decel() * rev_curve * gear_mult * ramp
}

/// v0.4.19: one physics frame of the Jake brake: takes speed off along the car's forward axis
/// (the same velocity write the game's physics component takes; we run on its update thread).
fn jake_brake_step(mode: u8, throttle_in: f32, handbrake: bool, idle_omega: f32, max_omega: f32, now_ms: u64) {
    let jmode = JakeBrakeMode::from_i64(HOOK_JAKE_MODE.load(Ordering::Relaxed) as i64);
    let last = HOOK_JAKE_LAST_MS.swap(now_ms, Ordering::Relaxed);
    let stop = || {
        HOOK_JAKE_ACTIVE.store(false, Ordering::Release);
        HOOK_JAKE_SINCE_MS.store(0, Ordering::Relaxed);
    };
    if jmode == JakeBrakeMode::Off
        || mode != HOOK_MODE_LOCKED_GEAR
        || HOOK_IS_REVERSE.load(Ordering::Relaxed)
        || HOOK_AUTO_MODE.load(Ordering::Relaxed)
        || HOOK_ANY_CLUTCH_HELD.load(Ordering::Relaxed)
        || HOOK_LAUNCH_UNTIL_MS.load(Ordering::Relaxed) > now_ms
    {
        stop();
        return;
    }
    let dt = if last == 0 { 0.0 } else { now_ms.saturating_sub(last).min(50) as f32 / 1000.0 };
    let first_fwd = HOOK_FIRST_FWD_IDX.load(Ordering::Relaxed);
    let gear = (HOOK_TARGET_GEAR.load(Ordering::Relaxed) - first_fwd + 1).clamp(0, 8) as i8;
    let c_eng = HOOK_CENGINE_PTR.load(Ordering::Acquire);
    let veh = TARGET_VEH_PTR.load(Ordering::Acquire);
    if !plausible(c_eng)
        || !plausible(veh)
        || engine::Pool::Vehicles.slot_of(veh) != Some(TARGET_VEH_SLOT.load(Ordering::Relaxed))
    {
        stop();
        return;
    }
    // SAFETY: `c_eng` is the hooked car's live `CEngine` and `veh` is verified live in the vehicle
    // pool at the hooked car's slot; this runs inside that car's own physics update.
    unsafe {
        let omega = engine::rd::<f32>(c_eng + CENGINE_OMEGA_OFF);
        let eng_max = engine::rd::<f32>(c_eng + CENGINE_MAX_OMEGA_OFF);
        let eng_idle = engine::rd::<f32>(c_eng + CENGINE_IDLE_OMEGA_OFF);
        let Some((eff_idle, eff_max)) = resolve_engine_omega_bounds(eng_idle, eng_max, idle_omega, max_omega) else {
            stop();
            return;
        };
        let rev_norm = (omega - eff_idle) / (eff_max - eff_idle).max(1.0);
        let Some(vel) = engine::velocity(veh) else {
            stop();
            return;
        };
        let fwd = engine::basis(veh)[1];
        let fwd_speed = vel.x * fwd.x + vel.y * fwd.y + vel.z * fwd.z;
        let since = HOOK_JAKE_SINCE_MS.load(Ordering::Relaxed);
        let was_active = since != 0;
        let engaged_ms = if since == 0 { 0 } else { now_ms.saturating_sub(since) };
        let airborne = HOOK_AIRBORNE.load(Ordering::Relaxed);
        let stalled = HOOK_STALLED.load(Ordering::Relaxed);
        if !jake_eligible(jmode, gear, rev_norm, fwd_speed, throttle_in, handbrake, airborne, stalled, was_active) {
            stop();
            return;
        }
        let a = compute_jake_decel(jmode, gear, rev_norm, fwd_speed, throttle_in, handbrake, airborne, stalled, engaged_ms, was_active);
        if since == 0 {
            HOOK_JAKE_SINCE_MS.store(now_ms.max(1), Ordering::Relaxed);
            HOOK_JAKE_DV_BITS.store(0f32.to_bits(), Ordering::Relaxed);
            HOOK_JAKE_START_SPEED_BITS.store(fwd_speed.to_bits(), Ordering::Relaxed);
            HOOK_JAKE_START_MS.store(now_ms, Ordering::Relaxed);
            HOOK_JAKE_ACTIVE.store(true, Ordering::Release);
        }
        HOOK_JAKE_SPEED_BITS.store(fwd_speed.to_bits(), Ordering::Relaxed);
        HOOK_JAKE_END_MS.store(now_ms, Ordering::Relaxed);
        let dv = (a * dt).min((fwd_speed - JAKE_MIN_SPEED).max(0.0));
        if dv > 0.0 && dv.is_finite() {
            let mut v = vel;
            v.x -= fwd.x * dv;
            v.y -= fwd.y * dv;
            v.z -= fwd.z * dv;
            if engine::set_velocity(veh, v) {
                let total = f32::from_bits(HOOK_JAKE_DV_BITS.load(Ordering::Relaxed)) + dv;
                HOOK_JAKE_DV_BITS.store(total.to_bits(), Ordering::Relaxed);
            }
        }
    }
}

const L3_CLUTCH_MOVED_NOTICE: &str =
    "Manual Transmission: L3 is no longer a clutch button (it also fires nitrous). Your controller clutch is now R1 / RB.";

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum EngineBrakingMode {
    Off = 0,
    Normal = 1,
    Strong = 2,
}

impl EngineBrakingMode {
    fn from_i64(v: i64) -> Self {
        match v {
            0 => Self::Off,
            2 => Self::Strong,
            _ => Self::Normal,
        }
    }
    fn next(self) -> Self {
        match self {
            Self::Off => Self::Normal,
            Self::Normal => Self::Strong,
            Self::Strong => Self::Off,
        }
    }
    fn label(self) -> &'static str {
        match self {
            Self::Off => "Off",
            Self::Normal => "Normal",
            Self::Strong => "Strong",
        }
    }
    fn base_peak_decel(self) -> f32 {
        match self {
            Self::Off => 0.0,
            Self::Normal => 2.35,
            Self::Strong => 3.65,
        }
    }
    fn max_decel(self) -> f32 {
        match self {
            Self::Off => 0.0,
            Self::Normal => 3.2,
            Self::Strong => 5.0,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum ClutchCreepMode {
    Off = 0,
    Gentle = 1,
    Normal = 2,
    Strong = 3,
}

impl ClutchCreepMode {
    fn from_i64(v: i64) -> Self {
        match v {
            0 => Self::Off,
            1 => Self::Gentle,
            2 => Self::Normal,
            3 => Self::Strong,
            _ => Self::Normal,
        }
    }
    fn from_u8(v: u8) -> Self {
        Self::from_i64(v as i64)
    }
    /// Backward-compatible config loader: prefers `mt.clutch_creep_mode` (`0..=3`), falling back
    /// to legacy boolean `mt.clutch_creep` (`true`/`1` -> `Normal`, `false`/`0` -> `Off`).
    fn from_stored(mode_val: Option<i64>, legacy_bool: Option<bool>) -> Self {
        match mode_val {
            Some(v) => Self::from_i64(v),
            None => match legacy_bool {
                Some(false) => Self::Off,
                Some(true) | None => Self::Normal,
            },
        }
    }
    fn next(self) -> Self {
        match self {
            Self::Off => Self::Gentle,
            Self::Gentle => Self::Normal,
            Self::Normal => Self::Strong,
            Self::Strong => Self::Off,
        }
    }
    fn label(self) -> &'static str {
        match self {
            Self::Off => "Off",
            Self::Gentle => "Gentle",
            Self::Normal => "Normal",
            Self::Strong => "Strong",
        }
    }
    fn first_gear_speed(self) -> f32 {
        match self {
            Self::Off => 0.0,
            Self::Gentle => CREEP_SPEED_FIRST_GENTLE,
            Self::Normal => CREEP_SPEED_FIRST_NORMAL,
            Self::Strong => CREEP_SPEED_FIRST_STRONG,
        }
    }
    fn reverse_gear_speed(self) -> f32 {
        match self {
            Self::Off => 0.0,
            Self::Gentle => CREEP_SPEED_REVERSE_GENTLE,
            Self::Normal => CREEP_SPEED_REVERSE_NORMAL,
            Self::Strong => CREEP_SPEED_REVERSE_STRONG,
        }
    }
    fn throttle_range(self) -> (f32, f32) {
        match self {
            Self::Off => (0.0, 0.0),
            Self::Gentle => (0.05, 0.10),
            Self::Normal => (0.075, 0.145),
            Self::Strong => (0.10, 0.22),
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum LaunchBiteMode {
    Off = 0,
    Normal = 1,
    Aggressive = 2,
}

impl LaunchBiteMode {
    fn from_i64(v: i64) -> Self {
        match v {
            0 => Self::Off,
            1 => Self::Normal,
            _ => Self::Aggressive,
        }
    }
    fn next(self) -> Self {
        match self {
            Self::Off => Self::Normal,
            Self::Normal => Self::Aggressive,
            Self::Aggressive => Self::Off,
        }
    }
    fn label(self) -> &'static str {
        match self {
            Self::Off => "Off",
            Self::Normal => "Normal",
            Self::Aggressive => "Aggressive",
        }
    }
    fn duration_ms(self) -> u64 {
        match self {
            Self::Off => 0,
            Self::Normal => LAUNCH_DURATION_NORMAL_MS,
            Self::Aggressive => LAUNCH_DURATION_AGGRESSIVE_MS,
        }
    }
    fn peak_accel(self) -> f32 {
        match self {
            Self::Off => 0.0,
            Self::Normal => 5.5,
            Self::Aggressive => 9.5,
        }
    }
}

#[derive(Clone, Copy, Default, Debug)]
struct LaunchBiteState {
    start_ms: u64,
    until_ms: u64,
    rev_ratio: f32,
    dir: i8, // +1 = forward (1st), -1 = reverse (R), 0 = inactive
}

impl LaunchBiteState {
    fn arm(&mut self, now_ms: u64, mode: LaunchBiteMode, rev_ratio: f32, dir: i8) {
        let dur = mode.duration_ms();
        if dur == 0 || rev_ratio < LAUNCH_REV_THRESHOLD || (dir != 1 && dir != -1) {
            return;
        }
        self.start_ms = now_ms;
        self.until_ms = now_ms.saturating_add(dur);
        self.rev_ratio = rev_ratio.clamp(0.0, 1.0);
        self.dir = dir;
    }

    fn cancel(&mut self) {
        self.start_ms = 0;
        self.until_ms = 0;
        self.rev_ratio = 0.0;
        self.dir = 0;
    }

    fn is_active(&self, now_ms: u64) -> bool {
        self.dir != 0 && self.until_ms > now_ms
    }

    fn remaining_frac(&self, now_ms: u64) -> f32 {
        if !self.is_active(now_ms) {
            return 0.0;
        }
        let total = self.until_ms.saturating_sub(self.start_ms).max(1);
        (self.until_ms.saturating_sub(now_ms) as f32 / total as f32).clamp(0.0, 1.0)
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum KeyboardPreset {
    Default = 0,
    QE = 1,
    RF = 2,
    NumPlusMinus = 3,
}

impl KeyboardPreset {
    fn from_i64(v: i64) -> Self {
        match v {
            1 => Self::QE,
            2 => Self::RF,
            3 => Self::NumPlusMinus,
            _ => Self::Default,
        }
    }
    fn next(self) -> Self {
        match self {
            Self::Default => Self::QE,
            Self::QE => Self::RF,
            Self::RF => Self::NumPlusMinus,
            Self::NumPlusMinus => Self::Default,
        }
    }
    fn label(self) -> &'static str {
        match self {
            Self::Default => "Default (PgUp/PgDn + LShift)",
            Self::QE => "E (Up) / Q (Down) + LShift",
            Self::RF => "R (Up) / F (Down) + LShift",
            Self::NumPlusMinus => "Num+ (Up) / Num- (Down) + LShift",
        }
    }
    fn shift_keys(self) -> Option<(Key, Key)> {
        match self {
            Self::Default => None,
            Self::QE => Some((Key::E, Key::Q)),
            Self::RF => Some((Key::R, Key::F)),
            Self::NumPlusMinus => Some((Key::NumpadAdd, Key::NumpadSubtract)),
        }
    }
}

fn is_excluded_model_label(label_lower: &str) -> bool {
    const EXCLUDE_KEYWORDS: &[&str] = &[
        "heli", "plane", "jet", "blimp", "chopper", "maverick", "frogger", "buzzard",
        "duster", "cuban", "mammatus", "velum", "shamal", "luxor", "lazer", "hydra",
        "cargobob", "annihilator", "polmav", "swift", "volatus", "skimmer", "dodo",
        "seabreeze", "besra", "miljet", "vestra", "nimbus", "alkonost", "strikeforce",
        "boat", "dinghy", "seashark", "suntrap", "tropic", "marquis", "squalo", "jetmax",
        "predator", "tug", "submersible", "kraken", "kosatka", "longfin", "kurtz",
        "bmx", "cruiser", "fixter", "scorcher", "tribike", "bicycle", "train", "freight",
    ];
    EXCLUDE_KEYWORDS.iter().any(|kw| label_lower.contains(kw))
}

/// Manual gears vs automatic selector (v0.4.0).
#[derive(Clone, Copy, PartialEq, Eq)]
#[cfg_attr(test, derive(Debug))]
enum TransMode {
    Manual = 0,
    Automatic = 1,
}

impl TransMode {
    fn from_i64(v: i64) -> Self {
        if v == 1 {
            Self::Automatic
        } else {
            Self::Manual
        }
    }
    fn toggle(self) -> Self {
        match self {
            Self::Manual => Self::Automatic,
            Self::Automatic => Self::Manual,
        }
    }
    fn label(self) -> &'static str {
        match self {
            Self::Manual => "Manual",
            Self::Automatic => "Automatic (P R N D 2 1)",
        }
    }
}

/// Automatic selector positions in gate order (v0.4.1): `P R N D 2 1`, like a real automatic.
/// Shift up moves one notch toward `1`, shift down one notch toward `P`, never skipping a position.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[cfg_attr(test, derive(Debug))]
enum AutoSel {
    P = 0,
    R = 1,
    N = 2,
    D = 3,
    L2 = 4,
    L1 = 5,
}

/// Max road speed (m/s) at which the selector may go into `P` (parking pawl lockout).
const PARK_MAX_SPEED: f32 = 1.5;

impl AutoSel {
    fn from_u8(v: u8) -> Self {
        match v {
            0 => Self::P,
            1 => Self::R,
            2 => Self::N,
            3 => Self::D,
            4 => Self::L2,
            _ => Self::L1,
        }
    }
    fn label(self) -> &'static str {
        match self {
            Self::P => "P",
            Self::R => "R",
            Self::N => "N",
            Self::L1 => "1",
            Self::L2 => "2",
            Self::D => "D",
        }
    }
    /// Highest logical forward gear the gearbox may use in this position (`None` = not a drive range).
    fn range_top(self, top_gear: i8) -> Option<i8> {
        match self {
            Self::L1 => Some(1),
            Self::L2 => Some(2.min(top_gear.max(1))),
            Self::D => Some(top_gear.max(1)),
            _ => None,
        }
    }
    /// One selector notch (`delta` = +1 toward `1`, -1 toward `P`). `P` is refused while rolling.
    fn step(self, delta: i8, abs_speed: f32) -> Self {
        let cur = self as i8;
        let mut next = (cur + delta.signum()).clamp(0, 5);
        if next == Self::P as i8 && abs_speed > PARK_MAX_SPEED {
            next = cur;
        }
        Self::from_u8(next as u8)
    }
}

/// Gear to start in when the player gets into a vehicle (v0.4.0).
#[derive(Clone, Copy, PartialEq, Eq)]
#[cfg_attr(test, derive(Debug))]
enum StartGear {
    /// What to pick for a car with no remembered gear that isn't already rolling.
    Neutral = 0,
    First = 1,
}

impl StartGear {
    fn from_i64(v: i64) -> Self {
        if v == 1 {
            Self::First
        } else {
            Self::Neutral
        }
    }
    fn toggle(self) -> Self {
        match self {
            Self::Neutral => Self::First,
            Self::First => Self::Neutral,
        }
    }
    fn label(self) -> &'static str {
        match self {
            Self::Neutral => "Neutral / Park",
            Self::First => "1st / Drive",
        }
    }
}

/// Gear (and automatic selector) remembered for a vehicle left with its engine running.
#[derive(Clone, Copy)]
#[cfg_attr(test, derive(Debug, PartialEq))]
struct RememberedGear {
    gear: i8,
    sel: AutoSel,
    model: u64,
    at_ms: u64,
}

const REMEMBER_MAX: usize = 8;
/// How long after leaving a vehicle we wait before checking whether its engine was left running
/// (a single Y/Triangle tap switches it off during the exit animation; a double tap leaves it on).
const REMEMBER_CHECK_AFTER_MS: u64 = 1500;
const REMEMBER_GIVE_UP_MS: u64 = 6000;

/// Pure start-gear decision when the player takes over a vehicle.
/// Returns `(gear, auto_sel)`.
#[allow(clippy::too_many_arguments)]
fn resolve_start_gear(
    remembered: Option<RememberedGear>,
    model: u64,
    engine_on: bool,
    fwd_speed: f32,
    real_gear_logical: Option<i8>,
    is_real_reverse: bool,
    start: StartGear,
    auto: bool,
) -> (i8, AutoSel) {
    if let Some(r) = remembered {
        if engine_on && r.model == model {
            return (r.gear, r.sel);
        }
    }
    if fwd_speed < -1.0 || (is_real_reverse && fwd_speed.abs() > 0.5) {
        return (-1, AutoSel::R);
    }
    if fwd_speed > 1.5 {
        if let Some(g) = real_gear_logical {
            return (g.max(1), AutoSel::D);
        }
        return (1, AutoSel::D);
    }
    match (start, auto) {
        (StartGear::Neutral, false) => (0, AutoSel::N),
        (StartGear::Neutral, true) => (0, AutoSel::P),
        (StartGear::First, false) => (1, AutoSel::D),
        (StartGear::First, true) => (1, AutoSel::D),
    }
}

/// Logical gear the automatic selector stands for this tick (`D`/`2`: the box's real gear).
/// v0.4.1 pure range hold for Automatic `D` / `2` / `1`: clamps the gearbox's current and target
/// gear indices into `[first_fwd, hi]`. Returns `(current, target)`.
fn clamp_auto_range_gears(cur: i32, tgt: i32, first_fwd: i32, hi: i32) -> (i32, i32) {
    let hi = hi.max(first_fwd);
    (cur.clamp(first_fwd, hi), tgt.clamp(first_fwd, hi))
}

fn auto_sel_gear(sel: AutoSel, info: &TransInfo) -> i8 {
    match sel {
        AutoSel::P | AutoSel::N => 0,
        AutoSel::R => -1,
        AutoSel::L1 | AutoSel::L2 | AutoSel::D => {
            let top = sel.range_top(info.top_gear).unwrap_or(1);
            if info.current_gear >= info.first_fwd_idx {
                ((info.current_gear - info.first_fwd_idx + 1).clamp(1, top as i32)) as i8
            } else {
                1
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Mod State
// ---------------------------------------------------------------------------

struct State {
    // Persisted settings
    enabled: bool,
    clutch_mode: ClutchMode,
    auto_clutch_armed: bool,
    show_hud: bool,
    speed_units: SpeedUnits,
    rev_limiter: bool,
    /// v0.4.8: exhaust backfire on a high-rev lift-off in Neutral / clutch-in.
    free_rev_pops: bool,
    /// v0.4.10: roll coal mode (`ROLL_COAL_*`) and smoke intensity (percent).
    roll_coal: u8,
    smoke_intensity: u32,
    pop_armed: bool,
    last_pop_ms: u64,
    shift_throttle_cut: bool,
    engine_braking: EngineBrakingMode,
    /// v0.4.21: Jake brake per-car policy (`range::JAKE_POLICY_*`, Auto (Per Car) by default),
    /// configured strength (`Light`/`Medium`/`Strong`, Medium by default), and the resolved active
    /// mode (`jake_brake`) mirrored in `HOOK_JAKE_MODE`, plus per-car purchased Jake brakes.
    jake_policy: u8,
    jake_strength: JakeBrakeMode,
    jake_brake: JakeBrakeMode,
    jake_cars: BTreeMap<String, bool>,
    jake_sound: bool,
    /// v0.4.19: the last Jake brake pop (ms) and whether the brake was on at the last tick.
    jake_last_pop_ms: u64,
    jake_was_active: bool,
    /// Exhaust pops the game played for the current Jake brake (for the log).
    jake_pops: u32,
    /// v0.4.19/v0.4.21: the last `mt_jake_brake` / `mt_jake_policy` read from the config files.
    jake_file_cfg: Option<JakeBrakeMode>,
    jake_policy_file_cfg: Option<u8>,
    clutch_creep: ClutchCreepMode,
    launch_bite: LaunchBiteMode,
    stall_engine: bool,
    kb_preset: KeyboardPreset,
    ctrl_preset: ControllerPreset,
    ctrl_clutch: ControllerClutch,
    /// v0.4.7: on-screen notice still to show (retried until the game is up).
    pending_notice: Option<&'static str>,
    trans_mode: TransMode,
    start_gear: StartGear,
    /// v0.4.20: global range / splitter policy (`range::RS_AUTO` = per-vehicle default fit +
    /// purchased upgrades; or explicit global override `0..=3`), plus the resolved active mode
    /// (`range_mode`, `0..=3`) mirrored in `range::RS_MODE`.
    range_policy: u8,
    range_mode: u8,
    /// v0.4.20: purchased per-car gearbox upgrades (`<model_hash>:<PLATE>` -> `RS_RANGE`/`RS_SPLIT`/`RS_BOTH`),
    /// persisted in the mod's store under `mt.car.<key>`.
    car_boxes: BTreeMap<String, u8>,
    range_no_clutch: bool,
    range_pad: range::PadButton,
    split_pad: range::PadButton,
    /// v0.4.19: the pad button that cycles the range / splitter mode (Off by default).
    cycle_pad: range::PadButton,
    /// The range / splitter values the config files held at the last check (file changes apply,
    /// unchanged files never undo a menu change), and when the files were last read.
    range_file_cfg: Option<range::FileCfg>,
    range_cfg_checked_ms: u64,

    // Runtime drivetrain state
    auto_sel: AutoSel,
    remembered: BTreeMap<(usize, u32), RememberedGear>,
    pending_exit: Option<((usize, u32), RememberedGear)>,
    last_driven: Option<((usize, u32), RememberedGear)>,
    active_model: u64,
    active_plate: Option<String>,
    active_car_key: String,
    active_default_fit: u8,
    active_default_jake: bool,
    active_veh: Option<(usize, u32)>,
    active_trans: usize,
    gear: i8, // -1 = R, 0 = N, 1..=top_gear
    top_gear: i8,
    rev_idx: i32,
    first_fwd_idx: i32,
    rpm: f32,
    rpm_ratio: f32,
    idle_rpm: f32,
    redline_rpm: f32,
    stalled: bool,
    stall_accum_ms: u64,
    shift_cut_until: u64,
    clutch_latch_until: u64,
    grind_until: u64,
    rev_bounce_phase: u64,
    last_tick_ms: u64,
    prev_decoupled_speed: Option<f32>,
    was_channel_overridden: bool,
    was_decoupled: bool,
    downshift_surge_until: u64,
    burnout_active: bool,
    burnout_rev_ratio: f32,
    launch_bite_state: LaunchBiteState,

    // Controller, Keyboard Preset & Shift-bypass edge-detection state
    prev_ctrl_up: bool,
    prev_ctrl_down: bool,
    ctrl_up_down_since: u64,
    ctrl_down_down_since: u64,
    kb_up_down_since: u64,
    kb_down_down_since: u64,
    prev_kb_preset_up: bool,
    prev_kb_preset_down: bool,
    prev_bypass_up: bool,
    prev_bypass_down: bool,
    prev_bypass_neutral: bool,
    action_shifted_this_tick: bool,
    last_shift_ms: u64,

    // Resolved `[keys]` bindings (for true hold-to-clutch, Shift+rebound-key shifting,
    // and hold-gated in-car melee/conflict suppression)
    shift_up_keys: Vec<Key>,
    shift_down_keys: Vec<Key>,
    shift_up_bypass_keys: Vec<Key>,
    shift_down_bypass_keys: Vec<Key>,
    clutch_keys: Vec<Key>,
    neutral_bypass_keys: Vec<Key>,

    // Cached model exclusion & name maps (built lazily once from g.vehicle_models())
    model_cache_ready: bool,
    excluded_models: BTreeMap<u64, bool>,
    model_names: BTreeMap<u64, String>,

    // Scaleform HUD movie (owned in global `HUD_MOVIE_SLOT` for 60 Hz physics-thread live RPM push)
    movie_failed: bool,
    hud_visible: bool,
    last_ui_size: (f32, f32),
    last_hud_ms: u64,
    last_hud_state: Option<(i32, i32, i32, i32, u8, i32)>,

    // Scheduler handle
    tick_task: Option<TaskId>,
    /// v0.4.17: why the vehicle the player sits in is left to the game (logged once per change).
    off_reason: Option<&'static str>,
    /// v0.4.17: the gearbox hook staleness was logged for this car.
    hook_stale_logged: bool,
}

impl State {
    fn new() -> Self {
        Self {
            enabled: true,
            clutch_mode: ClutchMode::Auto,
            auto_clutch_armed: true,
            show_hud: true,
            speed_units: SpeedUnits::Mph,
            rev_limiter: true,
            free_rev_pops: true,
            roll_coal: ROLL_COAL_LOAD,
            smoke_intensity: 100,
            pop_armed: false,
            last_pop_ms: 0,
            shift_throttle_cut: true,
            engine_braking: EngineBrakingMode::Normal,
            jake_policy: range::JAKE_POLICY_AUTO,
            jake_strength: JakeBrakeMode::Medium,
            jake_brake: JakeBrakeMode::Off,
            jake_cars: BTreeMap::new(),
            jake_sound: true,
            jake_last_pop_ms: 0,
            jake_was_active: false,
            jake_pops: 0,
            jake_file_cfg: None,
            jake_policy_file_cfg: None,
            clutch_creep: ClutchCreepMode::Normal,
            launch_bite: LaunchBiteMode::Aggressive,
            stall_engine: true,
            kb_preset: KeyboardPreset::Default,
            ctrl_preset: ControllerPreset::Off,
            ctrl_clutch: ControllerClutch::Off,
            pending_notice: None,
            trans_mode: TransMode::Manual,
            start_gear: StartGear::Neutral,
            range_policy: range::RS_AUTO,
            range_mode: 0,
            car_boxes: BTreeMap::new(),
            range_no_clutch: false,
            range_pad: range::PadButton::DpadLeft,
            split_pad: range::PadButton::DpadRight,
            cycle_pad: range::PadButton::Off,
            range_file_cfg: None,
            range_cfg_checked_ms: 0,
            auto_sel: AutoSel::N,
            remembered: BTreeMap::new(),
            pending_exit: None,
            last_driven: None,
            active_model: 0,
            active_plate: None,
            active_car_key: String::new(),
            active_default_fit: 0,
            active_default_jake: false,
            active_veh: None,
            active_trans: 0,
            gear: 1,
            top_gear: 6,
            rev_idx: 0,
            first_fwd_idx: 1,
            rpm: DEFAULT_IDLE_RPM,
            rpm_ratio: 0.12,
            idle_rpm: DEFAULT_IDLE_RPM,
            redline_rpm: DEFAULT_REDLINE_RPM,
            stalled: false,
            stall_accum_ms: 0,
            shift_cut_until: 0,
            clutch_latch_until: 0,
            grind_until: 0,
            rev_bounce_phase: 0,
            last_tick_ms: 0,
            prev_decoupled_speed: None,
            was_channel_overridden: false,
            was_decoupled: false,
            downshift_surge_until: 0,
            burnout_active: false,
            burnout_rev_ratio: 0.0,
            launch_bite_state: LaunchBiteState::default(),
            prev_ctrl_up: false,
            prev_ctrl_down: false,
            ctrl_up_down_since: 0,
            ctrl_down_down_since: 0,
            kb_up_down_since: 0,
            kb_down_down_since: 0,
            prev_kb_preset_up: false,
            prev_kb_preset_down: false,
            prev_bypass_up: false,
            prev_bypass_down: false,
            prev_bypass_neutral: false,
            action_shifted_this_tick: false,
            last_shift_ms: 0,
            shift_up_keys: Vec::new(),
            shift_down_keys: Vec::new(),
            shift_up_bypass_keys: Vec::new(),
            shift_down_bypass_keys: Vec::new(),
            clutch_keys: Vec::new(),
            neutral_bypass_keys: Vec::new(),
            model_cache_ready: false,
            excluded_models: BTreeMap::new(),
            model_names: BTreeMap::new(),
            movie_failed: false,
            hud_visible: false,
            last_ui_size: (0.0, 0.0),
            last_hud_ms: 0,
            last_hud_state: None,
            tick_task: None,
            off_reason: None,
            hook_stale_logged: false,
        }
    }

    fn load(&mut self, g: &Game<'_>) {
        let s = g.store();
        self.enabled = s.get_bool("mt.enabled").unwrap_or(true);
        self.clutch_mode = ClutchMode::from_i64(s.get_i64("mt.clutch_mode").unwrap_or(0));
        self.auto_clutch_armed = s.get_bool("mt.auto_clutch_armed").unwrap_or(true);
        HOOK_AUTO_CLUTCH_ARMED.store(self.auto_clutch_armed, Ordering::Relaxed);
        self.show_hud = s.get_bool("mt.hud").unwrap_or(true);
        traffic::ENABLED.store(s.get_bool("traffic.patient").unwrap_or(false), Ordering::Relaxed);
        traffic::PATIENCE_S.store(
            s.get_i64("traffic.patience_s").map_or(60, |v| v.clamp(0, 3_600) as u32),
            Ordering::Relaxed,
        );
        self.speed_units = SpeedUnits::from_i64(s.get_i64("mt.units").unwrap_or(0));
        HOOK_HUD_SPEED_UNITS.store(self.speed_units as u8, Ordering::Relaxed);
        self.rev_limiter = s.get_bool("mt.rev_limiter").unwrap_or(true);
        self.free_rev_pops = s.get_bool("mt.free_rev_pops").unwrap_or(true);
        // 0.4.9 saved an on/off toggle; Off stays Off, On becomes the new default (Load-based).
        self.roll_coal = match s.get_i64("mt.roll_coal_mode") {
            Some(v) if (0..=2).contains(&v) => v as u8,
            _ => match s.get_bool("mt.roll_coal") {
                Some(false) => ROLL_COAL_OFF,
                _ => ROLL_COAL_LOAD,
            },
        };
        ROLL_COAL_MODE.store(self.roll_coal, Ordering::Relaxed);
        self.smoke_intensity = match s.get_i64("mt.smoke_intensity") {
            Some(v) if (0..=200).contains(&v) && SMOKE_INTENSITY_STEPS.contains(&(v as u32)) => v as u32,
            _ => 100,
        };
        SMOKE_INTENSITY_PCT.store(self.smoke_intensity, Ordering::Relaxed);
        self.shift_throttle_cut = s.get_bool("mt.shift_throttle_cut").unwrap_or(true);
        HOOK_SHIFT_THROTTLE_CUT.store(self.shift_throttle_cut, Ordering::Relaxed);
        self.engine_braking = match s.get_i64("mt.engine_braking_mode") {
            Some(v) => EngineBrakingMode::from_i64(v),
            None => {
                if s.get_bool("mt.engine_braking").unwrap_or(true) {
                    EngineBrakingMode::Normal
                } else {
                    EngineBrakingMode::Off
                }
            }
        };
        // v0.4.21: Jake brake defaults to Auto (Per Car) at Medium strength so heavy splitter
        // trucks and the Phantom have it out of the box while regular cars stay stock until bought.
        self.jake_policy = match s.get_i64("mt.jake_policy") {
            Some(v) if (0..=2).contains(&v) => v as u8,
            _ => range::JAKE_POLICY_AUTO,
        };
        self.jake_strength = match s.get_i64("mt.jake_strength") {
            Some(v) if (1..=3).contains(&v) => JakeBrakeMode::from_strength_i64(v),
            _ => match s.get_i64("mt.jake_brake") {
                Some(v) if (1..=3).contains(&v) => JakeBrakeMode::from_strength_i64(v),
                _ => JakeBrakeMode::Medium,
            },
        };
        self.jake_cars.clear();
        for key in s.keys() {
            if let Some(car_key) = key.strip_prefix(range::JAKE_CAR_STORE_PREFIX) {
                if let Some(v) = s.get_i64(&key) {
                    if v != 0 && !car_key.is_empty() {
                        self.jake_cars.insert(String::from(car_key), true);
                    }
                }
            }
        }
        self.refresh_active_jake_mode();
        self.jake_sound = s.get_bool("mt.jake_sound").unwrap_or(true);
        self.clutch_creep = ClutchCreepMode::from_stored(
            s.get_i64("mt.clutch_creep_mode"),
            s.get_bool("mt.clutch_creep"),
        );
        HOOK_CLUTCH_CREEP_MODE.store(self.clutch_creep as u8, Ordering::Relaxed);
        self.launch_bite = LaunchBiteMode::from_i64(s.get_i64("mt.launch_bite").unwrap_or(2));
        HOOK_LAUNCH_BITE_MODE.store(self.launch_bite as u8, Ordering::Relaxed);
        self.stall_engine = s.get_bool("mt.stall_engine").unwrap_or(true);
        self.kb_preset = KeyboardPreset::from_i64(s.get_i64("mt.kb_preset").unwrap_or(0));
        self.ctrl_preset = ControllerPreset::from_i64(s.get_i64("mt.ctrl_preset").unwrap_or(0));
        let (ctrl_clutch, l3_moved) = migrate_ctrl_clutch(s.get_i64("mt.ctrl_clutch").unwrap_or(0));
        self.ctrl_clutch = ctrl_clutch;
        if l3_moved {
            let _ = s.set("mt.ctrl_clutch", self.ctrl_clutch as i64);
            viper::log!("manual-transmission: saved controller clutch was L3 (removed in 0.4.7), switched to R1");
            self.pending_notice = Some(L3_CLUTCH_MOVED_NOTICE);
        }
        self.trans_mode = TransMode::from_i64(s.get_i64("mt.trans_mode").unwrap_or(0));
        HOOK_AUTO_MODE.store(self.trans_mode == TransMode::Automatic, Ordering::Relaxed);
        self.start_gear = StartGear::from_i64(s.get_i64("mt.start_gear").unwrap_or(0));
        // v0.4.20: default policy is Auto (Per Car) so factory off-road/truck fits and per-car
        // shop upgrades work out of the box. Explicit `mt.range_policy` (0..=4) overrides it.
        self.range_policy = match s.get_i64("mt.range_policy") {
            Some(v) if (0..=4).contains(&v) => v as u8,
            _ => range::RS_AUTO,
        };
        self.car_boxes.clear();
        for key in s.keys() {
            if let Some(car_key) = key.strip_prefix(range::CAR_STORE_PREFIX) {
                if let Some(v) = s.get_i64(&key) {
                    let bits = (v.clamp(0, 3) as u8) & range::RS_BOTH;
                    if bits != 0 && !car_key.is_empty() {
                        self.car_boxes.insert(String::from(car_key), bits);
                    }
                }
            }
        }
        self.range_no_clutch = s.get_bool("mt.range_without_clutch").unwrap_or(false);
        self.range_pad = s
            .get_i64("mt.range_pad")
            .map_or(range::PadButton::DpadLeft, |v| range::PadButton::from_u8(v.clamp(0, 3) as u8));
        self.split_pad = s
            .get_i64("mt.splitter_pad")
            .map_or(range::PadButton::DpadRight, |v| range::PadButton::from_u8(v.clamp(0, 3) as u8));
        self.cycle_pad = s
            .get_i64("mt.range_mode_pad")
            .map_or(range::PadButton::Off, |v| range::PadButton::from_u8(v.clamp(0, 3) as u8));
        self.refresh_active_range_mode();
    }

    /// Purchased gearbox upgrade for the currently active car, if any.
    fn active_installed_fit(&self) -> Option<u8> {
        if self.active_car_key.is_empty() {
            return None;
        }
        self.car_boxes.get(&self.active_car_key).copied()
    }

    /// The active car's own hardware fit (purchased upgrade, else factory default fit).
    fn active_fitted_box(&self) -> u8 {
        self.active_installed_fit().unwrap_or(self.active_default_fit) & range::RS_BOTH
    }

    /// Recomputes `self.range_mode` from `range_policy` + the active car's default/installed fit
    /// and mirrors it to the physics hook atomics.
    fn refresh_active_range_mode(&mut self) {
        self.range_mode = range::resolve_effective_mode(
            self.range_policy,
            self.active_default_fit,
            self.active_installed_fit(),
        );
        self.publish_range_settings();
    }

    /// Purchased Jake brake for the currently active car, if any.
    fn active_installed_jake(&self) -> Option<bool> {
        if self.active_car_key.is_empty() {
            return None;
        }
        self.jake_cars.get(&self.active_car_key).copied()
    }

    /// Whether the active car's own hardware includes a Jake brake (purchased or factory default).
    fn active_fitted_jake(&self) -> bool {
        self.active_installed_jake().unwrap_or(self.active_default_jake)
    }

    /// Recomputes `self.jake_brake` from `jake_policy`, `jake_strength`, and the active car's
    /// default/purchased Jake brake fit, and mirrors it to `HOOK_JAKE_MODE`.
    fn refresh_active_jake_mode(&mut self) {
        let on = range::resolve_effective_jake(
            self.jake_policy,
            self.active_default_jake,
            self.active_installed_jake(),
        );
        self.jake_brake = if on {
            self.jake_strength
        } else {
            JakeBrakeMode::Off
        };
        HOOK_JAKE_MODE.store(self.jake_brake as u8, Ordering::Relaxed);
    }

    /// Friendly display label for the currently active vehicle (name + plate when known).
    fn active_car_label(&self) -> String {
        let name = self
            .model_names
            .get(&self.active_model)
            .cloned()
            .unwrap_or_else(|| format!("{:#x}", self.active_model));
        match self.active_plate.as_deref() {
            Some(p) if !p.is_empty() => format!("{name} [{p}]"),
            _ => name,
        }
    }

    /// v0.4.15: mirrors the range / splitter settings into the atomics the physics hook reads.
    fn publish_range_settings(&self) {
        range::RS_MODE.store(self.range_mode, Ordering::Relaxed);
        range::RS_NO_CLUTCH.store(self.range_no_clutch, Ordering::Relaxed);
        range::RS_RANGE_PAD.store(self.range_pad as u8, Ordering::Relaxed);
        range::RS_SPLIT_PAD.store(self.split_pad as u8, Ordering::Relaxed);
        range::RS_CYCLE_PAD.store(self.cycle_pad as u8, Ordering::Relaxed);
        if self.range_mode & range::RS_RANGE == 0 {
            // v0.4.19: high range is the stock gearing, so a range switched back on starts there.
            range::RS_HIGH.store(true, Ordering::Relaxed);
        }
        if self.range_mode & range::RS_SPLIT == 0 {
            range::RS_SPLIT_HIGH.store(false, Ordering::Relaxed);
        }
    }

    /// v0.4.15: re-reads the config files (the mod's toml and `viper.toml`) every 2 s: a range /
    /// splitter setting follows a file value when that value changed (or on the first read), so a
    /// menu change stays until the file is edited. (The keys are VIper actions, bound by VIper.)
    fn reload_range_config(&mut self, g: &Game<'_>, now: u64) {
        if self.range_cfg_checked_ms != 0 && now.saturating_sub(self.range_cfg_checked_ms) < 2000 {
            return;
        }
        self.range_cfg_checked_ms = now;
        let merged = read_merged_config();
        let f = range::read_file_cfg(&merged);
        // v0.4.21: `[mod] mt_jake_policy = "auto" | "off" | "always"` and
        // `[mod] mt_jake_brake = "off" | "light" | "medium" | "strong"`.
        let mut jake_changed = false;
        let jake_pol = merged.get("mod.mt_jake_policy").and_then(range::parse_jake_policy);
        if let Some(v) = jake_pol
            .filter(|&v| self.jake_policy_file_cfg.is_none() || self.jake_policy_file_cfg != Some(v))
        {
            if self.jake_policy != v {
                self.jake_policy = v;
                jake_changed = true;
                viper::log!("manual-transmission: jake policy from config: {}", range::jake_policy_label(v));
            }
        }
        if jake_pol.is_some() {
            self.jake_policy_file_cfg = jake_pol;
        }
        let jake = merged.get("mod.mt_jake_brake").and_then(JakeBrakeMode::parse);
        if let Some(v) = jake.filter(|&v| self.jake_file_cfg.is_none() || self.jake_file_cfg != Some(v)) {
            if v == JakeBrakeMode::Off {
                if self.jake_policy != range::JAKE_POLICY_OFF {
                    self.jake_policy = range::JAKE_POLICY_OFF;
                    jake_changed = true;
                    viper::log!("manual-transmission: jake brake from config: Off");
                }
            } else if self.jake_strength != v {
                self.jake_strength = v;
                jake_changed = true;
                viper::log!("manual-transmission: jake brake strength from config: {}", v.label());
            }
        }
        if jake.is_some() {
            self.jake_file_cfg = jake;
        }
        if jake_changed {
            self.refresh_active_jake_mode();
            self.save(g);
        }
        let last = self.range_file_cfg.unwrap_or_default();
        let first = self.range_file_cfg.is_none();
        let mut changed = false;
        if let Some(v) = f.mode.filter(|&v| first || last.mode != Some(v)) {
            changed |= self.range_policy != v;
            self.range_policy = v;
        }
        if let Some(v) = f.no_clutch.filter(|&v| first || last.no_clutch != Some(v)) {
            changed |= self.range_no_clutch != v;
            self.range_no_clutch = v;
        }
        if let Some(v) = f.range_pad.filter(|&v| first || last.range_pad != Some(v)) {
            changed |= self.range_pad != v;
            self.range_pad = v;
        }
        if let Some(v) = f.split_pad.filter(|&v| first || last.split_pad != Some(v)) {
            changed |= self.split_pad != v;
            self.split_pad = v;
        }
        if let Some(v) = f.cycle_pad.filter(|&v| first || last.cycle_pad != Some(v)) {
            changed |= self.cycle_pad != v;
            self.cycle_pad = v;
        }
        self.range_file_cfg = Some(f);
        if changed {
            self.refresh_active_range_mode();
            viper::log!(
                "manual-transmission: range / splitter from config: {} (effective {}), without clutch {}, pad {} / {}",
                range::policy_label(self.range_policy),
                range::mode_label(self.range_mode),
                self.range_no_clutch,
                self.range_pad.label(),
                self.split_pad.label()
            );
            self.save(g);
        }
    }

    fn save(&self, g: &Game<'_>) {
        let s = g.store();
        let _ = s.set("mt.enabled", self.enabled);
        let _ = s.set("mt.clutch_mode", self.clutch_mode as i64);
        let _ = s.set("mt.auto_clutch_armed", self.auto_clutch_armed);
        let _ = s.set("mt.hud", self.show_hud);
        let _ = s.set("mt.units", self.speed_units as i64);
        let _ = s.set("mt.rev_limiter", self.rev_limiter);
        let _ = s.set("mt.free_rev_pops", self.free_rev_pops);
        let _ = s.set("mt.roll_coal", self.roll_coal != ROLL_COAL_OFF);
        let _ = s.set("mt.roll_coal_mode", self.roll_coal as i64);
        let _ = s.set("mt.smoke_intensity", self.smoke_intensity as i64);
        let _ = s.set("mt.shift_throttle_cut", self.shift_throttle_cut);
        let _ = s.set("mt.engine_braking_mode", self.engine_braking as i64);
        let _ = s.set("mt.jake_policy", self.jake_policy as i64);
        let _ = s.set("mt.jake_strength", self.jake_strength as i64);
        let _ = s.set("mt.jake_brake", self.jake_brake as i64);
        let _ = s.set("mt.jake_sound", self.jake_sound);
        let _ = s.set("mt.clutch_creep_mode", self.clutch_creep as i64);
        let _ = s.set("mt.launch_bite", self.launch_bite as i64);
        let _ = s.set("mt.stall_engine", self.stall_engine);
        let _ = s.set("mt.kb_preset", self.kb_preset as i64);
        let _ = s.set("mt.ctrl_preset", self.ctrl_preset as i64);
        let _ = s.set("mt.ctrl_clutch", self.ctrl_clutch as i64);
        let _ = s.set("mt.trans_mode", self.trans_mode as i64);
        let _ = s.set("mt.start_gear", self.start_gear as i64);
        let _ = s.set("mt.range_policy", self.range_policy as i64);
        let _ = s.set("mt.range_splitter", self.range_mode as i64);
        let _ = s.set("mt.range_without_clutch", self.range_no_clutch);
        let _ = s.set("mt.range_pad", self.range_pad as i64);
        let _ = s.set("mt.splitter_pad", self.split_pad as i64);
        let _ = s.set("mt.range_mode_pad", self.cycle_pad as i64);
        let _ = s.set("traffic.patient", traffic::ENABLED.load(Ordering::Relaxed));
        let _ = s.set("traffic.patience_s", i64::from(traffic::PATIENCE_S.load(Ordering::Relaxed)));
    }

    /// v0.4.20: buys and installs `target` (`RS_RANGE`, `RS_SPLIT`, or `RS_BOTH`) on the active
    /// vehicle, deducting in-game wallet cash and persisting the part per car (`model:plate`).
    fn buy_gearbox_upgrade(&mut self, g: &Game<'_>, target: u8) {
        let Ok(me) = g.player() else {
            let _ = g.notify("Manual Transmission: Player not ready.");
            return;
        };
        let Ok(Some(veh)) = me.vehicle() else {
            let _ = g.notify("Manual Transmission: Get in a vehicle to buy a gearbox upgrade.");
            return;
        };
        if self.active_veh.is_none() || self.active_model == 0 {
            let model = veh.model().map(|m| m.hash()).unwrap_or(0);
            if model == 0 {
                let _ = g.notify("Manual Transmission: Get in a ground vehicle first.");
                return;
            }
            self.active_model = model;
            self.active_plate = read_vehicle_plate(veh.address());
            self.active_car_key = range::car_store_key(model, self.active_plate.as_deref());
            self.active_default_fit = range::default_fit(model, read_model_veh_type_label(model));
            self.active_default_jake = range::default_jake_fit(model);
        }
        let current = self.active_fitted_box();
        let Some(cost) = range::upgrade_cost(current, target) else {
            let _ = g.notify(&format!(
                "Manual Transmission: {} already fitted on {}.",
                range::fit_short_label(target),
                self.active_car_label()
            ));
            return;
        };
        let cash = match me.cash() {
            Ok(c) => c,
            Err(_) => {
                let _ = g.notify("Manual Transmission: Can't access your wallet cash right now.");
                return;
            }
        };
        if cash < cost {
            viper::log!(
                "manual-transmission: buy {} refused: need ${cost}, have ${cash}",
                range::fit_short_label(target)
            );
            let _ = g.notify(&format!(
                "Manual Transmission: Need {} cash for {} (you have {}).",
                range::format_dollars(cost),
                range::fit_short_label(target),
                range::format_dollars(cash)
            ));
            return;
        }
        if let Err(e) = me.remove_item(viper::Item::CURRENCY_CASH, cost) {
            viper::log!("manual-transmission: cash debit of ${cost} failed: {e}");
            let _ = g.notify("Manual Transmission: Couldn't complete purchase from wallet cash.");
            return;
        }
        let store_key = format!("{}{}", range::CAR_STORE_PREFIX, self.active_car_key);
        self.car_boxes.insert(self.active_car_key.clone(), target & range::RS_BOTH);
        let s = g.store();
        let _ = s.set(&store_key, (target & range::RS_BOTH) as i64);
        if self.range_policy == 0 {
            self.range_policy = range::RS_AUTO;
        }
        self.refresh_active_range_mode();
        range::reset_box();
        self.save(g);
        let _ = s.save();
        let car = self.active_car_label();
        let part = range::fit_short_label(target);
        let price = range::format_dollars(cost);
        viper::log!(
            "manual-transmission: bought {part} for {car} (key={}, cost={price}, cash_before=${cash})",
            self.active_car_key
        );
        let _ = g.notify(&format!("Manual Transmission: Installed {part} on {car} ({price})."));
    }

    /// v0.4.20: removes a purchased gearbox upgrade from the active car, restoring its stock fit.
    fn remove_gearbox_upgrade(&mut self, g: &Game<'_>) {
        if self.active_car_key.is_empty() || self.car_boxes.remove(&self.active_car_key).is_none() {
            let _ = g.notify("Manual Transmission: No purchased gearbox upgrade on this vehicle.");
            return;
        }
        let store_key = format!("{}{}", range::CAR_STORE_PREFIX, self.active_car_key);
        let s = g.store();
        let _ = s.remove(&store_key);
        self.refresh_active_range_mode();
        range::reset_box();
        self.save(g);
        let _ = s.save();
        let car = self.active_car_label();
        let stock = range::fit_short_label(self.active_default_fit);
        viper::log!("manual-transmission: removed purchased gearbox upgrade on {car} (back to {stock})");
        let _ = g.notify(&format!("Manual Transmission: Restored {car} to stock ({stock})."));
    }

    /// v0.4.21: buys and installs a persistent Jake brake on the active vehicle, deducting
    /// wallet cash and saving under `mt.jake_car.<model>:<plate>`.
    fn buy_jake_brake(&mut self, g: &Game<'_>) {
        let Ok(me) = g.player() else {
            let _ = g.notify("Manual Transmission: Player not ready.");
            return;
        };
        let Ok(Some(veh)) = me.vehicle() else {
            let _ = g.notify("Manual Transmission: Get in a vehicle to buy a Jake brake.");
            return;
        };
        if self.active_veh.is_none() || self.active_model == 0 {
            let model = veh.model().map(|m| m.hash()).unwrap_or(0);
            if model == 0 {
                let _ = g.notify("Manual Transmission: Get in a ground vehicle first.");
                return;
            }
            self.active_model = model;
            self.active_plate = read_vehicle_plate(veh.address());
            self.active_car_key = range::car_store_key(model, self.active_plate.as_deref());
            self.active_default_fit = range::default_fit(model, read_model_veh_type_label(model));
            self.active_default_jake = range::default_jake_fit(model);
        }
        let Some(cost) = range::jake_upgrade_cost(self.active_fitted_jake()) else {
            let _ = g.notify(&format!(
                "Manual Transmission: Jake Brake already fitted on {}.",
                self.active_car_label()
            ));
            return;
        };
        let cash = match me.cash() {
            Ok(c) => c,
            Err(_) => {
                let _ = g.notify("Manual Transmission: Can't access your wallet cash right now.");
                return;
            }
        };
        if cash < cost {
            viper::log!(
                "manual-transmission: buy Jake Brake refused: need ${cost}, have ${cash}"
            );
            let _ = g.notify(&format!(
                "Manual Transmission: Need {} cash for Jake Brake (you have {}).",
                range::format_dollars(cost),
                range::format_dollars(cash)
            ));
            return;
        }
        if let Err(e) = me.remove_item(viper::Item::CURRENCY_CASH, cost) {
            viper::log!("manual-transmission: Jake Brake cash debit of ${cost} failed: {e}");
            let _ = g.notify("Manual Transmission: Couldn't complete purchase from wallet cash.");
            return;
        }
        let store_key = format!("{}{}", range::JAKE_CAR_STORE_PREFIX, self.active_car_key);
        self.jake_cars.insert(self.active_car_key.clone(), true);
        let s = g.store();
        let _ = s.set(&store_key, 1i64);
        if self.jake_policy == range::JAKE_POLICY_OFF {
            self.jake_policy = range::JAKE_POLICY_AUTO;
        }
        self.refresh_active_jake_mode();
        self.save(g);
        let _ = s.save();
        let car = self.active_car_label();
        let price = range::format_dollars(cost);
        viper::log!(
            "manual-transmission: bought Jake Brake for {car} (key={}, cost={price}, cash_before=${cash}, active={})",
            self.active_car_key,
            self.jake_brake.label()
        );
        let _ = g.notify(&format!("Manual Transmission: Installed Jake Brake on {car} ({price})."));
    }

    /// v0.4.21: removes a purchased Jake brake from the active vehicle, restoring its stock fit.
    fn remove_jake_brake(&mut self, g: &Game<'_>) {
        if self.active_car_key.is_empty() || self.jake_cars.remove(&self.active_car_key).is_none() {
            let _ = g.notify("Manual Transmission: No purchased Jake Brake on this vehicle.");
            return;
        }
        let store_key = format!("{}{}", range::JAKE_CAR_STORE_PREFIX, self.active_car_key);
        let s = g.store();
        let _ = s.remove(&store_key);
        self.refresh_active_jake_mode();
        self.save(g);
        let _ = s.save();
        let car = self.active_car_label();
        let stock = if self.active_default_jake { "Stock Jake" } else { "None" };
        viper::log!("manual-transmission: removed purchased Jake Brake on {car} (back to {stock})");
        let _ = g.notify(&format!("Manual Transmission: Removed Jake Brake on {car} ({stock})."));
    }

    fn ensure_model_cache(&mut self, g: &Game<'_>) {
        if self.model_cache_ready {
            return;
        }
        self.model_cache_ready = true;
        for vm in g.vehicle_models() {
            let label = vm.label();
            let h = vm.model.hash();
            self.excluded_models.insert(h, is_excluded_model_label(&label.to_lowercase()));
            if !label.is_empty() {
                self.model_names.insert(h, label);
            }
        }
    }

    fn load_keybindings(&mut self) {
        let cfg = read_merged_config();
        let parse_chords = |name: &str, default: &[Chord]| -> Vec<Chord> {
            let full = format!("keys.{name}");
            match cfg.get(&full) {
                Some(v) => match keys::parse_bindings(v) {
                    Ok(chords) => chords,
                    Err(_) => default.to_vec(),
                },
                None => default.to_vec(),
            }
        };
        let default_up = [Chord::new(Key::PageUp), Chord::new(Key::PageUp).shift()];
        let default_down = [Chord::new(Key::PageDown), Chord::new(Key::PageDown).shift()];
        let up_chords = parse_chords("shift_up", &default_up);
        let down_chords = parse_chords("shift_down", &default_down);
        self.shift_up_keys = up_chords.iter().map(|c| c.key).collect();
        self.shift_down_keys = down_chords.iter().map(|c| c.key).collect();
        self.shift_up_bypass_keys = extract_shift_bypass_keys(&up_chords);
        self.shift_down_bypass_keys = extract_shift_bypass_keys(&down_chords);
        self.clutch_keys = parse_chords("clutch", &[])
            .into_iter()
            .map(|c| c.key)
            .collect();
        HOOK_BOUND_CLUTCH_KEY0.store(
            self.clutch_keys.first().map(|k| k.vk()).unwrap_or(0),
            Ordering::Relaxed,
        );
        HOOK_BOUND_CLUTCH_KEY1.store(
            self.clutch_keys.get(1).map(|k| k.vk()).unwrap_or(0),
            Ordering::Relaxed,
        );
        self.neutral_bypass_keys = extract_shift_bypass_keys(&parse_chords("neutral", &[]));
    }

    fn is_shift_down(kb: &keys::KeyTable) -> bool {
        (kb.0[VK_LSHIFT] & g_layout::KEY_DOWN) != 0
            || (kb.0[VK_RSHIFT] & g_layout::KEY_DOWN) != 0
            || (kb.0[VK_SHIFT] & g_layout::KEY_DOWN) != 0
    }

    fn is_ctrl_clutch_down(&self, g: &Game<'_>, xinput_buttons: u16) -> bool {
        if HOOK_INSTALLED.load(Ordering::Acquire) && HOOK_CTRL_CLUTCH_HELD.load(Ordering::Acquire) {
            return true;
        }
        let game_down = clutch_game_controls(self.ctrl_clutch)
            .iter()
            .any(|&c| ctrl_active(g, c));
        resolve_controller_clutch_input(self.ctrl_clutch, xinput_buttons, game_down)
    }

    fn is_clutch_held(&self, g: &Game<'_>, now_ms: u64, xinput_buttons: u16) -> bool {
        let kb = read_game_keyboard();
        let shift_down = Self::is_shift_down(&kb);
        let bound_down = self.clutch_keys.iter().any(|&k| kb.is_down(k));
        let ctrl_clutch_down = self.is_ctrl_clutch_down(g, xinput_buttons);
        is_clutch_engaged_state(
            self.clutch_mode,
            now_ms,
            self.clutch_latch_until,
            shift_down,
            bound_down,
            ctrl_clutch_down,
        )
    }

    fn hide_hud(&mut self, _g: &Game<'_>) {
        if self.hud_visible {
            HOOK_HUD_VISIBLE.store(false, Ordering::Release);
            HOOK_HUD_RESET_SMOOTH.store(true, Ordering::Release);
            with_hud_movie_blocking(|slot| {
                if let Some(mv) = slot.as_mut() {
                    let _ = mv.call("root.setVisible", &[MovieArg::Bool(false)]);
                    mv.hide();
                }
            });
            self.hud_visible = false;
            self.last_hud_state = None;
        }
    }

    fn update_hud(&mut self, g: &Game<'_>, now_ms: u64, speed_mps: f32, status: i32) {
        if !self.show_hud || self.movie_failed {
            self.hide_hud(g);
            return;
        }
        let has_movie = with_hud_movie_blocking(|slot| slot.is_some());
        if !has_movie {
            let (slot_idx, _) = link::slot();
            // SAFETY: called on VIper's home thread inside the hook; `TACH_GFX` is a valid GFX.
            match unsafe { ui::Movie::load_bytes(TACH_GFX, slot_idx) } {
                Ok(mv) => {
                    with_hud_movie_blocking(|slot| {
                        *slot = Some(mv);
                    });
                    self.last_ui_size = (0.0, 0.0);
                    self.last_hud_state = None;
                }
                Err(e) => {
                    viper::log!("manual-transmission: failed to load tachometer.gfx: {e}");
                    self.movie_failed = true;
                    return;
                }
            }
            return;
        }

        // Prefer live 60 Hz physics-hook RPM/speed telemetry when fresh, falling back to `State`.
        let live_seq = HOOK_LIVE_RPM_SEQ.load(Ordering::Acquire);
        let live_ms = HOOK_LIVE_RPM_MS.load(Ordering::Relaxed);
        let use_live = live_seq > 0 && now_ms.saturating_sub(live_ms) <= 150;
        let (eff_rpm_ratio, eff_rpm, eff_speed_mps) = if use_live {
            let smooth = f32::from_bits(HOOK_SMOOTH_RPM_BITS.load(Ordering::Relaxed));
            let raw_norm = f32::from_bits(HOOK_LIVE_RPM_NORM_BITS.load(Ordering::Relaxed));
            let r = if smooth.is_finite() {
                smooth.clamp(0.0, 1.0)
            } else if raw_norm.is_finite() {
                raw_norm.clamp(0.0, 1.0)
            } else {
                self.rpm_ratio.clamp(0.0, 1.0)
            };
            let live_rpm = f32::from_bits(HOOK_LIVE_RPM_BITS.load(Ordering::Relaxed));
            let live_spd = f32::from_bits(HOOK_LIVE_SPEED_MPS_BITS.load(Ordering::Relaxed));
            (
                r,
                if live_rpm.is_finite() { live_rpm } else { self.rpm },
                if live_spd.is_finite() { live_spd } else { speed_mps.abs() },
            )
        } else {
            (self.rpm_ratio.clamp(0.0, 1.0), self.rpm, speed_mps.abs())
        };

        // Keep HUD anchored to bottom-right at any UI resolution (720p/1080p/1440p/4K).
        // SAFETY: called on VIper's home thread inside the game hook.
        let (ui_w, ui_h) = unsafe { ui::ui_size() }.unwrap_or((1920.0, 1080.0));
        let need_layout =
            (ui_w - self.last_ui_size.0).abs() > 0.5 || (ui_h - self.last_ui_size.1).abs() > 0.5;
        let just_shown = !self.hud_visible;

        let rpm_ratio = eff_rpm_ratio as f64;
        let rpm_pct = (rpm_ratio * 1000.0 + 0.5) as i32;
        let rpm_int = (((eff_rpm.max(0.0) + 25.0) as i32) / 50) * 50;
        let spd_int = self.speed_units.convert_mps(eff_speed_mps);
        let unit_id = self.speed_units as u8;
        HOOK_HUD_SPEED_UNITS.store(unit_id, Ordering::Relaxed);

        let (gear_code, gear_str) = self.hud_gear();
        let hud_key = (gear_code, rpm_pct, rpm_int, spd_int, unit_id, status);
        let urgent = just_shown
            || self.last_hud_state.is_none_or(|prev| {
                prev.0 != gear_code || prev.4 != unit_id || prev.5 != status
            });
        let should_send = self.last_hud_state != Some(hud_key)
            && (urgent || now_ms.saturating_sub(self.last_hud_ms) >= HUD_LIVE_PUSH_MIN_MS);

        if !need_layout && !just_shown && !should_send {
            return;
        }

        let unit = self.speed_units.label();

        let (layout_ok, shown_ok, sent_ok) = with_hud_movie_blocking(|slot| {
            let Some(mv) = slot.as_mut() else {
                return (false, false, false);
            };
            if !mv.ready() {
                return (false, false, false);
            }
            let l_ok = if need_layout {
                mv.call(
                    "root.setLayout",
                    &[MovieArg::Num(ui_w as f64), MovieArg::Num(ui_h as f64)],
                )
                .is_ok()
            } else {
                false
            };
            let s_ok = if just_shown {
                if mv.show().is_err() {
                    return (l_ok, false, false);
                }
                let _ = mv.call("root.setVisible", &[MovieArg::Bool(true)]);
                true
            } else {
                false
            };
            let u_ok = if should_send || s_ok {
                mv.call(
                    "root.update",
                    &[
                        MovieArg::Str(&gear_str),
                        MovieArg::Num(rpm_ratio),
                        MovieArg::Int(rpm_int),
                        MovieArg::Int(spd_int),
                        MovieArg::Str(unit),
                        MovieArg::Int(status),
                    ],
                )
                .is_ok()
            } else {
                false
            };
            // Test builds only (`--features hud-trace`): what the HUD shows after a gear change.
            #[cfg(feature = "hud-trace")]
            if u_ok && self.last_hud_state.is_none_or(|prev| prev.0 != gear_code) {
                if let Ok(ui::Out::Str(shown)) = mv.call("root.shown", &[]) {
                    viper::log!("manual-transmission: hud-trace sent {gear_str} shows {shown}");
                }
            }
            (l_ok, s_ok, u_ok)
        });

        if layout_ok {
            self.last_ui_size = (ui_w, ui_h);
        }
        if shown_ok {
            self.hud_visible = true;
            HOOK_HUD_RESET_SMOOTH.store(true, Ordering::Release);
            HOOK_HUD_VISIBLE.store(true, Ordering::Release);
        }
        if sent_ok {
            self.last_hud_state = Some(hud_key);
            self.last_hud_ms = now_ms;
        }
    }

    fn is_auto(&self) -> bool {
        self.trans_mode == TransMode::Automatic
    }

    /// Gear text for the HUD: the selector in Automatic mode, the gear in Manual mode.
    /// v0.4.15: with the range box / splitter on, "L3" / "H5" / "4+" (the code changes with every
    /// label, for the HUD's change check).
    fn hud_gear(&self) -> (i32, String) {
        if self.is_auto() {
            (1000 + self.auto_sel as i32, String::from(self.auto_sel.label()))
        } else {
            let high = range::RS_HIGH.load(Ordering::Relaxed);
            let split = range::RS_SPLIT_HIGH.load(Ordering::Relaxed);
            let mut buf = [0u8; 4];
            let label = range::gear_label_into(&mut buf, self.gear, self.range_mode, high, split);
            let code = (self.gear as i32) * 16 + (self.range_mode as i32) * 4 + (high as i32) * 2 + split as i32;
            (code, String::from(label))
        }
    }

    /// Player just left the vehicle they were driving: queue a check whether its engine was left
    /// running (see `process_pending_exit`).
    fn note_exit(&mut self, now_ms: u64) {
        let Some((key, mut r)) = self.last_driven.take() else { return };
        self.remembered.remove(&key);
        r.at_ms = now_ms;
        self.pending_exit = Some((key, r));
    }

    /// On foot after an exit: once the exit animation is over, remember the gear only if the
    /// vehicle's engine is still running (left running with a double tap of Y / Triangle).
    fn process_pending_exit(&mut self, g: &Game<'_>, now_ms: u64) {
        let Some((key, r)) = self.pending_exit else { return };
        let age = now_ms.saturating_sub(r.at_ms);
        if age < REMEMBER_CHECK_AFTER_MS {
            return;
        }
        if age > REMEMBER_GIVE_UP_MS {
            self.pending_exit = None;
            return;
        }
        let Ok(list) = g.nearby_vehicles(40.0) else { return };
        let found = list
            .iter()
            .find(|v| v.address() == key.0 && v.slot() == key.1);
        self.pending_exit = None;
        let Some(v) = found else { return };
        let same_model = v.model().map(|m| m.hash()).unwrap_or(0) == r.model;
        if same_model && v.is_engine_on().unwrap_or(false) {
            if self.remembered.len() >= REMEMBER_MAX {
                if let Some(oldest) = self
                    .remembered
                    .iter()
                    .min_by_key(|(_, e)| e.at_ms)
                    .map(|(k, _)| *k)
                {
                    self.remembered.remove(&oldest);
                }
            }
            self.remembered.insert(key, r);
        }
    }

    /// Maps our logical gear (`-1` = R, `1..=top_gear`) to GTA VI's `CTransmission` gear index.
    fn engine_gear_index(&self, gear: i8) -> i32 {
        if gear < 0 {
            self.rev_idx
        } else {
            self.first_fwd_idx + (gear.max(1) as i32 - 1)
        }
    }

    fn release_active_transmission(&mut self) {
        HOOK_MODE.store(HOOK_MODE_OFF, Ordering::Release);
        HOOK_PREV_MODE.store(HOOK_MODE_OFF, Ordering::Release);
        HOOK_FREE_REV_ACTIVE.store(false, Ordering::Release);
        HOOK_FREE_REV_THROTTLE_BITS.store(0, Ordering::Release);
        HOOK_FREE_REV_OMEGA_BITS.store(0, Ordering::Release);
        HOOK_FREE_REV_LAST_MS.store(0, Ordering::Release);
        HOOK_FREE_REV_BOUNCE_MS.store(0, Ordering::Release);
        HOOK_CENGINE_PTR.store(0, Ordering::Release);
        HOOK_CTRL_MODE.store(CTRL_OVERRIDE_OFF, Ordering::Release);
        TARGET_CTRL_PTR.store(0, Ordering::Release);
        TARGET_TRANS_PTR.store(0, Ordering::Release);
        TARGET_VEH_PTR.store(0, Ordering::Release);
        TARGET_VEH_SLOT.store(0, Ordering::Relaxed);
        reset_physics_ctrl_state();
        reset_launch_bite_atomics();
        if self.active_trans != 0 {
            restore_transmission(self.active_trans);
            self.active_trans = 0;
        }
    }

    fn reset_vehicle_state(&mut self) {
        self.release_active_transmission();
        // v0.4.19: a new car starts in high range (stock gearing) with the split low.
        range::reset_box();
        self.active_veh = None;
        self.active_model = 0;
        self.active_plate = None;
        self.active_car_key.clear();
        self.active_default_fit = 0;
        self.active_default_jake = false;
        self.refresh_active_range_mode();
        self.refresh_active_jake_mode();
        self.stalled = false;
        self.stall_accum_ms = 0;
        self.shift_cut_until = 0;
        self.clutch_latch_until = 0;
        self.grind_until = 0;
        self.action_shifted_this_tick = false;
        self.prev_decoupled_speed = None;
        self.was_channel_overridden = false;
        self.was_decoupled = false;
        self.downshift_surge_until = 0;
        self.burnout_active = false;
        self.burnout_rev_ratio = 0.0;
        self.launch_bite_state.cancel();
    }
}

// ---------------------------------------------------------------------------
// Vehicle eligibility & shifting helpers
// ---------------------------------------------------------------------------

fn check_ground_vehicle(
    g: &Game<'_>,
    me: &viper::Ped<'_>,
    veh: &Vehicle<'_>,
    st: &mut State,
) -> Option<TransInfo> {
    ground_vehicle_check(g, me, veh, st).ok()
}

/// v0.4.18: whether the player can drive. The game's death state is 0 at good health and 1 or 2 in
/// its low-health bands (hurt, still alive and driving: measured, 200 max health reads 1 at 45 and
/// 30, 2 at 10 and 3). Before 0.4.18 only 0 counted, so a game loaded with the player hurt (a save
/// that starts at low health) left every car to the game until the health came back up.
fn player_alive(s: DeathState) -> bool {
    matches!(s, DeathState::Alive | DeathState::Other(1) | DeathState::Other(2))
}

/// v0.4.17: [`check_ground_vehicle`] with the reason a vehicle is left to the game (for the log).
fn ground_vehicle_check(
    g: &Game<'_>,
    me: &viper::Ped<'_>,
    veh: &Vehicle<'_>,
    st: &mut State,
) -> core::result::Result<TransInfo, &'static str> {
    match me.death_state() {
        Ok(s) if player_alive(s) => {}
        Ok(_) => return Err("the player is down, dying or dead"),
        Err(_) => return Err("the player's death state can't be read"),
    }
    if g.cutscene_active() {
        return Err("a cutscene is running");
    }

    // Only active while the player is the driver.
    let driver = match veh.driver() {
        Ok(Some(d)) => d,
        Ok(None) => return Err("the vehicle has no driver"),
        Err(_) => return Err("the vehicle's driver can't be read"),
    };
    if driver.address() != me.address() {
        return Err("the player is not the driver");
    }

    // Must have at least 2 wheels (excludes boats, jet skis, submarines, skid helis).
    let wheels = veh.wheel_count().map_err(|_| "the wheel count can't be read")?;
    if wheels < 2 {
        return Err("fewer than 2 wheels");
    }

    // Exclude aircraft with landing gear.
    if has_landing_gear(veh.address()) {
        return Err("an aircraft (landing gear)");
    }

    st.ensure_model_cache(g);
    if let Ok(model) = veh.model() {
        if st.excluded_models.get(&model.hash()).copied().unwrap_or(false) {
            return Err("a model the mod leaves alone");
        }
    }

    // Must have a real geared `CTransmission` (excludes 1-speed EVs/CVTs & non-transmission vehicles).
    let info = read_trans_info(veh.address()).ok_or("no gearbox found")?;
    if info.is_cvt {
        return Err("a CVT / electric drive");
    }
    if info.num_gears < 2 {
        return Err("a single-speed gearbox");
    }

    Ok(info)
}

/// v0.4.17: whether the gearbox call site holds the game's own call again (the hook was undone by
/// someone else). Never true before the hook was installed.
fn gearbox_hook_undone() -> bool {
    if !HOOK_INSTALLED.load(Ordering::Acquire) {
        return false;
    }
    let site = game_addr(TRANS_UPDATE_CALL_RVA);
    if !readable(site, 5) {
        return false;
    }
    // SAFETY: the 5 bytes were checked committed and readable just above.
    let (op, rel) = unsafe { (*(site as *const u8), core::ptr::read_unaligned((site + 1) as *const i32)) };
    op == 0xE8 && (site + 5).wrapping_add(rel as isize as usize) == game_addr(TRANS_UPDATE_ORIG_RVA)
}

/// v0.4.17: puts everything back in place: the gearbox hook (if someone undid it), the vehicle
/// state (the current car is picked up fresh), the model list and the drive tick. Logs why.
fn rearm(g: &Game<'_>, state: &Rc<RefCell<State>>, why: &str) {
    let hook = if gearbox_hook_undone() {
        HOOK_INSTALLED.store(false, Ordering::Release);
        match install_gearbox_hook() {
            Ok(_) => "gearbox hook was undone: installed again",
            Err(e) => e,
        }
    } else if HOOK_INSTALLED.load(Ordering::Acquire) {
        "gearbox hook in place"
    } else {
        match install_gearbox_hook() {
            Ok(_) => "gearbox hook installed",
            Err(e) => e,
        }
    };
    let since = SIM_TICK_MS.load(Ordering::Relaxed);
    let ago = if since == 0 { 0 } else { sys::now_ms().saturating_sub(since) };
    viper::log!("manual-transmission: re-armed ({why}; drive tick last ran {ago} ms ago; {hook})");
    if let Ok(mut st) = state.try_borrow_mut() {
        st.hide_hud(g);
        st.reset_vehicle_state();
        st.off_reason = None;
        st.model_cache_ready = false;
        st.excluded_models.clear();
    }
    sync_tick_task(g, state);
}

fn try_shift(g: &Game<'_>, state: &Rc<RefCell<State>>, delta: i8) {
    let _ = try_shift_result(g, state, delta);
}

fn try_shift_result(g: &Game<'_>, state: &Rc<RefCell<State>>, delta: i8) -> (i8, bool) {
    let now = sys::now_ms();
    if bus::any_menu_blocking(now) {
        return (state.try_borrow().map(|st| st.gear).unwrap_or(0), false);
    }
    let Ok(mut st) = state.try_borrow_mut() else {
        return (0, false);
    };
    if !st.enabled || !can_shift_now(now, st.last_shift_ms) {
        return (st.gear, false);
    }
    let Ok(me) = g.player() else { return (st.gear, false) };
    let Ok(Some(veh)) = me.vehicle() else { return (st.gear, false) };
    let Some(info) = check_ground_vehicle(g, &me, &veh, &mut st) else {
        return (st.gear, false);
    };
    st.top_gear = info.top_gear;
    st.rev_idx = info.rev_idx;
    st.first_fwd_idx = info.first_fwd_idx;

    if st.is_auto() {
        // Automatic selector: `simulation_tick` publishes the new position on its next tick.
        let speed = f32::from_bits(HOOK_FWD_SPEED_BITS.load(Ordering::Relaxed));
        let speed = if speed.is_finite() { speed.abs() } else { 0.0 };
        let prev_sel = st.auto_sel;
        st.auto_sel = st.auto_sel.step(delta, speed);
        st.gear = auto_sel_gear(st.auto_sel, &info);
        HOOK_LOGICAL_GEAR.store(st.gear as i32, Ordering::Relaxed);
        HOOK_AUTO_SEL.store(st.auto_sel as u8, Ordering::Relaxed);
        st.last_shift_ms = now;
        st.action_shifted_this_tick = true;
        return (st.gear, st.auto_sel != prev_sel);
    }

    let target = (st.gear + delta).clamp(-1, st.top_gear);
    if target == st.gear {
        return (st.gear, false);
    }

    // In Manual Clutch mode, shifting into any drive gear (R or 1..top) requires the clutch.
    // Shifting into Neutral (0) is always allowed.
    // While armed with `auto_clutch_armed` enabled, temporarily act as Auto Clutch and ignore
    // manual clutch inputs so drive-by shooting never disengages the drivetrain or grinds gears.
    // v0.4.1: effective armed state (weapon seen within `ARMED_GRACE_MS`, or drive-by aim held).
    let driver_armed = note_driver_armed(now, game_says_armed(g, &me));
    let armed_block = armed_clutch_block(st.auto_clutch_armed, st.ctrl_clutch, driver_armed);
    let eff_clutch_mode = effective_clutch_mode(st.clutch_mode, st.auto_clutch_armed, driver_armed);
    let pad_state = pad::read_game_pad(now);
    let ext_pedal = ext_clutch_pedal_now(now);
    let clutch_held = (ext_pedal >= EXT_CLUTCH_DISENGAGE_THRESHOLD)
        || (!(armed_block || HOOK_CLUTCH_PRESS_IGNORED.load(Ordering::Acquire))
            && st.is_clutch_held(g, now, pad_state.buttons));
    let clutch_for_shift = clutch_held || ext_pedal >= EXT_CLUTCH_SHIFT_THRESHOLD;
    if eff_clutch_mode == ClutchMode::Manual && target != 0 && !clutch_for_shift {
        st.grind_until = now.saturating_add(GRIND_FLASH_MS);
        return (st.gear, false);
    }

    let was_upshift = st.gear >= 1 && target > st.gear;
    let was_downshift = target >= 1 && target < st.gear;
    st.gear = target;
    HOOK_LOGICAL_GEAR.store(target as i32, Ordering::Relaxed);
    st.last_shift_ms = now;
    st.action_shifted_this_tick = true;
    st.stall_accum_ms = 0;
    let apply_shift_cut = !clutch_held && should_apply_shift_cut(was_upshift, st.shift_throttle_cut);
    if apply_shift_cut {
        st.shift_cut_until = now.saturating_add(SHIFT_CUT_MS);
        HOOK_SHIFT_CUT_UNTIL_MS.store(st.shift_cut_until, Ordering::Relaxed);
    }
    if was_downshift {
        st.downshift_surge_until = now.saturating_add(DOWNSHIFT_SURGE_MS);
    }
    if target != 0 && st.clutch_latch_until > now {
        st.clutch_latch_until = now.saturating_add(120);
        HOOK_CLUTCH_LATCH_UNTIL_MS.store(st.clutch_latch_until, Ordering::Relaxed);
    }

    // Publish immediately to the physics hook so there is zero 16ms delay on shift!
    // If the player is still holding the clutch, stay disengaged until they release it.
    if st.active_trans == info.ptr {
        if target == 0 || apply_shift_cut || clutch_held {
            let free_rev_active = target == 0 || clutch_held;
            if !free_rev_active {
                HOOK_FREE_REV_OMEGA_BITS.store(0, Ordering::Relaxed);
            }
            HOOK_FREE_REV_ACTIVE.store(free_rev_active, Ordering::Release);
            HOOK_MODE.store(HOOK_MODE_DISENGAGED, Ordering::Release);
            publish_ctrl_override(CTRL_OVERRIDE_THROTTLE_ONLY, 0.0, 0.0);
        } else {
            HOOK_FREE_REV_ACTIVE.store(false, Ordering::Release);
            HOOK_FREE_REV_THROTTLE_BITS.store(0, Ordering::Relaxed);
            HOOK_FREE_REV_OMEGA_BITS.store(0, Ordering::Relaxed);
            HOOK_TARGET_GEAR.store(st.engine_gear_index(target), Ordering::Relaxed);
            HOOK_IS_REVERSE.store(target < 0, Ordering::Relaxed);
            HOOK_MODE.store(HOOK_MODE_LOCKED_GEAR, Ordering::Release);
        }
    }
    (st.gear, true)
}

/// v0.4.22: Direct gear selection (`-1` = R, `0` = N, `1..=8` = forward gear) for H-pattern
/// shifters and wheel mods via `set_gear`. Intentionally skips the 45 ms paddle debounce so
/// rapid physical `1 -> N -> 2` gate transitions never get dropped and leave the car in Neutral.
fn try_set_gear(g: &Game<'_>, state: &Rc<RefCell<State>>, requested: i8) -> (i8, bool) {
    let now = sys::now_ms();
    if bus::any_menu_blocking(now) {
        return (state.try_borrow().map(|st| st.gear).unwrap_or(0), false);
    }
    let Ok(mut st) = state.try_borrow_mut() else {
        return (0, false);
    };
    if !st.enabled {
        return (st.gear, false);
    }
    let Ok(me) = g.player() else { return (st.gear, false) };
    let Ok(Some(veh)) = me.vehicle() else { return (st.gear, false) };
    let Some(info) = check_ground_vehicle(g, &me, &veh, &mut st) else {
        return (st.gear, false);
    };
    st.top_gear = info.top_gear;
    st.rev_idx = info.rev_idx;
    st.first_fwd_idx = info.first_fwd_idx;

    if st.is_auto() {
        st.auto_sel = auto_sel_from_h_shifter(requested);
        st.gear = auto_sel_gear(st.auto_sel, &info);
        HOOK_LOGICAL_GEAR.store(st.gear as i32, Ordering::Relaxed);
        HOOK_AUTO_SEL.store(st.auto_sel as u8, Ordering::Relaxed);
        st.last_shift_ms = now;
        st.action_shifted_this_tick = true;
        st.stall_accum_ms = 0;
        return (st.gear, true);
    }

    let target = requested.clamp(-1, st.top_gear);
    if target == st.gear {
        return (st.gear, true);
    }

    let driver_armed = note_driver_armed(now, game_says_armed(g, &me));
    let armed_block = armed_clutch_block(st.auto_clutch_armed, st.ctrl_clutch, driver_armed);
    let eff_clutch_mode = effective_clutch_mode(st.clutch_mode, st.auto_clutch_armed, driver_armed);
    let pad_state = pad::read_game_pad(now);
    let ext_pedal = ext_clutch_pedal_now(now);
    let clutch_held = (ext_pedal >= EXT_CLUTCH_DISENGAGE_THRESHOLD)
        || (!(armed_block || HOOK_CLUTCH_PRESS_IGNORED.load(Ordering::Acquire))
            && st.is_clutch_held(g, now, pad_state.buttons));
    let clutch_for_shift = clutch_held || ext_pedal >= EXT_CLUTCH_SHIFT_THRESHOLD;
    if eff_clutch_mode == ClutchMode::Manual && target != 0 && !clutch_for_shift {
        st.grind_until = now.saturating_add(GRIND_FLASH_MS);
        return (st.gear, false);
    }

    let was_upshift = st.gear >= 1 && target > st.gear;
    let was_downshift = target >= 1 && target < st.gear;
    st.gear = target;
    HOOK_LOGICAL_GEAR.store(target as i32, Ordering::Relaxed);
    st.last_shift_ms = now;
    st.action_shifted_this_tick = true;
    st.stall_accum_ms = 0;
    let apply_shift_cut = !clutch_held && should_apply_shift_cut(was_upshift, st.shift_throttle_cut);
    if apply_shift_cut {
        st.shift_cut_until = now.saturating_add(SHIFT_CUT_MS);
        HOOK_SHIFT_CUT_UNTIL_MS.store(st.shift_cut_until, Ordering::Relaxed);
    }
    if was_downshift {
        st.downshift_surge_until = now.saturating_add(DOWNSHIFT_SURGE_MS);
    }
    if target != 0 && st.clutch_latch_until > now {
        st.clutch_latch_until = now.saturating_add(120);
        HOOK_CLUTCH_LATCH_UNTIL_MS.store(st.clutch_latch_until, Ordering::Relaxed);
    }

    if st.active_trans == info.ptr {
        if target == 0 || apply_shift_cut || clutch_held {
            let free_rev_active = target == 0 || clutch_held;
            if !free_rev_active {
                HOOK_FREE_REV_OMEGA_BITS.store(0, Ordering::Relaxed);
            }
            HOOK_FREE_REV_ACTIVE.store(free_rev_active, Ordering::Release);
            HOOK_MODE.store(HOOK_MODE_DISENGAGED, Ordering::Release);
            publish_ctrl_override(CTRL_OVERRIDE_THROTTLE_ONLY, 0.0, 0.0);
        } else {
            HOOK_FREE_REV_ACTIVE.store(false, Ordering::Release);
            HOOK_FREE_REV_THROTTLE_BITS.store(0, Ordering::Relaxed);
            HOOK_FREE_REV_OMEGA_BITS.store(0, Ordering::Relaxed);
            HOOK_TARGET_GEAR.store(st.engine_gear_index(target), Ordering::Relaxed);
            HOOK_IS_REVERSE.store(target < 0, Ordering::Relaxed);
            HOOK_MODE.store(HOOK_MODE_LOCKED_GEAR, Ordering::Release);
        }
    }
    (st.gear, true)
}

fn shift_to_neutral(g: &Game<'_>, state: &Rc<RefCell<State>>) {
    let now = sys::now_ms();
    if bus::any_menu_blocking(now) {
        return;
    }
    let mut st = state.borrow_mut();
    if !st.enabled || !can_shift_now(now, st.last_shift_ms) {
        return;
    }
    let Ok(me) = g.player() else { return };
    let Ok(Some(veh)) = me.vehicle() else { return };
    if let Some(info) = check_ground_vehicle(g, &me, &veh, &mut st) {
        st.gear = 0;
        st.auto_sel = AutoSel::N;
        HOOK_LOGICAL_GEAR.store(0, Ordering::Relaxed);
        st.last_shift_ms = now;
        st.action_shifted_this_tick = true;
        st.stall_accum_ms = 0;
        if st.active_trans == info.ptr {
            HOOK_FREE_REV_ACTIVE.store(true, Ordering::Release);
            HOOK_MODE.store(HOOK_MODE_DISENGAGED, Ordering::Release);
            publish_ctrl_override(CTRL_OVERRIDE_THROTTLE_ONLY, 0.0, 0.0);
        }
    }
}

fn engage_clutch_latch(state: &Rc<RefCell<State>>) {
    let now = sys::now_ms();
    if bus::any_menu_blocking(now) {
        return;
    }
    let mut st = state.borrow_mut();
    if st.enabled
        && !armed_clutch_block(st.auto_clutch_armed, st.ctrl_clutch, driver_armed_now(now))
        && !HOOK_CLUTCH_PRESS_IGNORED.load(Ordering::Acquire)
    {
        st.clutch_latch_until = now.saturating_add(CLUTCH_LATCH_MS);
        HOOK_CLUTCH_LATCH_UNTIL_MS.store(st.clutch_latch_until, Ordering::Relaxed);
    }
}

/// Switches between Manual gears and the Automatic selector (keybind `transmission_mode`, menu).
/// The current gear carries over: Manual N -> Automatic N, a forward gear -> D, R -> R.
fn toggle_trans_mode(g: &Game<'_>, state: &Rc<RefCell<State>>) {
    if bus::any_menu_blocking(sys::now_ms()) {
        return;
    }
    let mut st = state.borrow_mut();
    if !st.enabled {
        return;
    }
    st.trans_mode = st.trans_mode.toggle();
    apply_trans_mode_switch(&mut st);
    st.save(g);
    let label = st.trans_mode.label();
    drop(st);
    let _ = g.notify(&format!("Manual Transmission: {label}"));
}

/// v0.4.20: the `range_mode` action (keyboard Y by default): Auto (Per Car) -> Off -> Range ->
/// Splitter -> Range + Splitter -> Auto, saved, with a notification.
fn cycle_range_mode(g: &Game<'_>, state: &Rc<RefCell<State>>) {
    if bus::any_menu_blocking(sys::now_ms()) {
        return;
    }
    let mut st = state.borrow_mut();
    if !st.enabled {
        return;
    }
    st.range_policy = range::next_policy(st.range_policy);
    st.refresh_active_range_mode();
    st.save(g);
    let policy_lbl = range::policy_label(st.range_policy);
    let eff_lbl = range::mode_label(st.range_mode);
    drop(st);
    viper::log!("manual-transmission: range / splitter policy -> {policy_lbl} (effective {eff_lbl}, key)");
    let _ = g.notify(&format!("Manual Transmission: Range / Splitter: {policy_lbl}"));
}

fn apply_trans_mode_switch(st: &mut State) {
    let auto = st.is_auto();
    HOOK_AUTO_MODE.store(auto, Ordering::Relaxed);
    if auto {
        st.auto_sel = match st.gear {
            g if g < 0 => AutoSel::R,
            0 => AutoSel::N,
            _ => AutoSel::D,
        };
        st.stalled = false;
        st.clutch_latch_until = 0;
        HOOK_CLUTCH_LATCH_UNTIL_MS.store(0, Ordering::Relaxed);
        HOOK_CTRL_CLUTCH_HELD.store(false, Ordering::Relaxed);
        HOOK_ANY_CLUTCH_HELD.store(false, Ordering::Relaxed);
    } else {
        st.gear = match st.auto_sel {
            AutoSel::P | AutoSel::N => 0,
            AutoSel::R => -1,
            _ => st.gear.max(1),
        };
        HOOK_LOGICAL_GEAR.store(st.gear as i32, Ordering::Relaxed);
    }
    st.last_shift_ms = sys::now_ms();
}

// ---------------------------------------------------------------------------
// Pure drivetrain channel, clutch & neutral decay helpers (host unit-testable)
// ---------------------------------------------------------------------------

/// Resolves whether `hooked_set_channel` should override a `VehicleControl_SetChannel` write
/// for the player's active vehicle.
///
/// Returns `Some((new_val, new_flags, new_ttl_ms))` when the write must be intercepted, or `None`
/// to pass through untouched.
fn resolve_set_channel_override(
    ctrl_mode: u8,
    key: u64,
    _orig_val: f32,
    orig_flags: i32,
    orig_ttl_ms: i32,
    cmd_throttle: f32,
    cmd_brake: f32,
) -> Option<(f32, i32, i32)> {
    if ctrl_mode == CTRL_OVERRIDE_OFF {
        return None;
    }
    // Never clamp `orig_ttl_ms == 0` down to 1 ms! Native per-frame driver input often passes
    // `ttl_ms = 0`; holding for at least `CHANNEL_OVERRIDE_TTL_MS` (50 ms) guarantees the
    // override stays active across physics sub-steps without leaking throttle.
    let ttl = orig_ttl_ms.max(CHANNEL_OVERRIDE_TTL_MS).min(120);
    let flags = orig_flags | 1;
    if key == KEY_THROTTLE {
        return Some((cmd_throttle.clamp(-1.0, 1.0), flags, ttl));
    }
    if ctrl_mode == CTRL_OVERRIDE_FORCE && key == KEY_BRAKE {
        return Some((cmd_brake.clamp(0.0, 1.0), flags, ttl));
    }
    None
}

/// Returns `true` when the driver has a weapon equipped and `Auto-Clutch While Armed` is On,
/// temporarily switching clutch mode to Auto and ignoring manual clutch inputs for drive-bys.
fn is_armed_auto_clutch_override(auto_clutch_armed: bool, driver_armed: bool) -> bool {
    auto_clutch_armed && driver_armed
}

/// v0.4.1 pure armed signal: the game says the driver holds a weapon, or it said so within
/// `ARMED_GRACE_MS`, or drive-by aim is held right now.
fn armed_signal(game_armed: bool, now_ms: u64, armed_until_ms: u64, aim_intent: bool) -> bool {
    game_armed || now_ms < armed_until_ms || aim_intent
}

/// Records the home-thread armed check (`IS_PED_ARMED` / weapon in hand) and returns the effective
/// armed state shared with the 60 Hz physics poller.
fn note_driver_armed(now_ms: u64, game_armed: bool) -> bool {
    HOOK_DRIVER_ARMED.store(game_armed, Ordering::Release);
    if game_armed {
        HOOK_ARMED_UNTIL_MS.store(now_ms.saturating_add(ARMED_GRACE_MS), Ordering::Release);
    }
    driver_armed_now(now_ms)
}

/// Effective armed state (both threads): see [`armed_signal`].
fn driver_armed_now(now_ms: u64) -> bool {
    armed_signal(
        HOOK_DRIVER_ARMED.load(Ordering::Acquire),
        now_ms,
        HOOK_ARMED_UNTIL_MS.load(Ordering::Acquire),
        HOOK_AIM_INTENT.load(Ordering::Acquire),
    )
}

/// v0.4.1 pure press gate for `Auto-Clutch While Armed`: a clutch press that is held while armed
/// is ignored until every clutch input is released, even if the armed state drops mid-press (a
/// drive-by on the clutch button never opens the clutch, not even for a frame after holstering).
/// Returns whether clutch input may count this frame.
fn step_armed_clutch_gate(armed_override: bool, raw_clutch_down: bool, ignored: &mut bool) -> bool {
    if !raw_clutch_down {
        *ignored = false;
        return true;
    }
    if armed_override {
        *ignored = true;
    }
    !*ignored
}

/// v0.4.6 pure: whether the clutch button is a drive-by weapon button (R1 fires, L1 aims).
fn clutch_is_weapon_button(clutch: ControllerClutch) -> bool {
    matches!(clutch, ControllerClutch::RbR1 | ControllerClutch::LbL1)
}

/// v0.4.6 pure: whether clutch presses are blocked right now because the driver is armed
/// (`driver_armed`: weapon in hand, the 1.5 s weapon grace, or L1 aim and its 0.3 s grace).
/// `Auto-Clutch While Armed` blocks every clutch input; with it off, an R1/L1 clutch button is
/// still blocked, since while armed it is the fire/aim button and never the clutch. Before 0.4.6
/// the setting alone decided, so with it off a drive-by shot on R1 opened the clutch.
fn armed_clutch_block(auto_clutch_armed: bool, clutch: ControllerClutch, driver_armed: bool) -> bool {
    driver_armed && (auto_clutch_armed || clutch_is_weapon_button(clutch))
}

/// v0.4.1: whether held drive-by aim (`INPUT_VEH_AIM`, LB/L1 or right mouse) may count as armed.
/// Not when LB/L1 is itself the clutch or the shift-down button (aim and clutch would be one press).
fn aim_counts_as_armed(preset: ControllerPreset, clutch: ControllerClutch) -> bool {
    clutch != ControllerClutch::LbL1 && preset != ControllerPreset::LbRb
}

/// v0.4.5 pure: aim held now, or released less than [`AIM_GRACE_MS`] ago.
fn step_aim_grace(aim_held: bool, now_ms: u64, until_ms: &mut u64) -> bool {
    if aim_held {
        *until_ms = now_ms.saturating_add(AIM_GRACE_MS);
        return true;
    }
    now_ms < *until_ms
}

/// v0.4.2 pure: L1/LB aim is held on any source. A native DualSense reaches the mod only through
/// the game's actions unless another mod publishes its raw buttons, so every action is checked.
fn aim_input_held(veh_aim: bool, passenger_aim: bool, frontend_lb: bool, pad_buttons: u16) -> bool {
    veh_aim || passenger_aim || frontend_lb || (pad_buttons & XINPUT_LB) != 0
}

/// v0.4.2: the home thread's armed check. A weapon in hand, `IS_PED_ARMED`, or the aim camera
/// (drive-by aim), since in a vehicle the weapon is only in hand once the drive-by starts.
fn game_says_armed(g: &Game<'_>, me: &viper::Player<'_>) -> bool {
    me.weapon_in_hand().ok().flatten().is_some() || me.is_armed().unwrap_or(false) || g.is_aiming()
}

/// v0.4.5: every game action the configured clutch button drives in a vehicle. A native
/// DualSense (no XInput, and no raw buttons on the VIper bus outside mod menus) reaches the mod only
/// through these. Measured in a car on the game's own pad path: R1 drives `INPUT_VEH_ATTACK`
/// (drive-by fire), while `INPUT_FRONTEND_RB` stays up, so 0.4.3 never saw an R1 clutch press.
/// L1 drives `INPUT_VEH_AIM` only for about a second of a hold; `INPUT_OPEN_VEHICLE_TRUNK_MENU`
/// stays held. Pad A is the handbrake in GTA VI, so `INPUT_VEH_HANDBRAKE` is not an R1 source.
/// None of these may be in the clutch's own suppression list: a disabled action reads as up.
fn clutch_game_controls(clutch: ControllerClutch) -> &'static [Control] {
    const LB: [Control; 4] = [CTRL_FRONTEND_LB, CTRL_VEH_AIM, CTRL_VEH_PASSENGER_AIM, CTRL_OPEN_TRUNK_MENU];
    const RB: [Control; 2] = [CTRL_FRONTEND_RB, CTRL_VEH_ATTACK];
    match clutch {
        ControllerClutch::Off => &[],
        ControllerClutch::LbL1 => &LB,
        ControllerClutch::RbR1 => &RB,
    }
}

/// Whether any game action of the clutch button is held (thread-safe, see [`ctrl_active_raw`]).
fn game_clutch_down_raw(clutch: ControllerClutch) -> bool {
    clutch_game_controls(clutch).iter().any(|&c| ctrl_active_raw(c))
}

/// Raw pad bit of the configured clutch button (0 for `Off`).
fn clutch_pad_bit(clutch: ControllerClutch) -> u16 {
    match clutch {
        ControllerClutch::Off => 0,
        ControllerClutch::LbL1 => XINPUT_LB,
        ControllerClutch::RbR1 => XINPUT_RB,
    }
}

/// Names of the clutch-press trace bits, in [`clutch_trace_bits`] order.
/// v0.4.6: `aim_grace` = L1 aim held or let go < 0.3 s ago; `armed` = the combined armed state
/// (`game_armed` or `armed_grace` or `aim_grace`); `weapon_btn` = the clutch button is R1/L1;
/// `blocked` = the press is ignored because armed; `key` = `shift` or `bound` (keyboard).
const CLUTCH_TRACE_NAMES: [&str; 16] = [
    "pad", "game", "handbrake", "veh_attack", "aim", "game_armed", "armed_grace", "aim_grace",
    "armed", "weapon_btn", "blocked", "allowed", "auto_clutch_armed", "key", "shift", "bound",
];

/// v0.4.6 pure: packs the free-rev throttle trace: one byte each (percent) for the
/// [`THROTTLE_CONTROLS`] values, the XInput trigger and the combined throttle, then W, the gear
/// (+1, so R = 0) and the clutch / free-rev flags.
fn rev_trace_bits(
    vals: [f32; 5],
    pad_rt: f32,
    w_down: bool,
    throttle_in: f32,
    gear: i32,
    clutch: bool,
    free_rev: bool,
) -> u64 {
    let pct = |v: f32| (v.clamp(0.0, 1.0) * 100.0 + 0.5) as u64;
    let mut b = 0u64;
    // `VEH_CAR_ACCELERATE` (index 4) shares the byte with the first four's maximum: the line has
    // room for four sources, and it reads the same R2 as `fly_up` / `context_rt`.
    for (i, v) in vals.iter().take(4).enumerate() {
        let v = if i == 2 { v.max(vals[4]) } else { *v };
        b |= pct(v) << (8 * i);
    }
    b |= pct(pad_rt) << 32;
    b |= pct(throttle_in) << 40;
    b |= ((gear + 1).clamp(0, 15) as u64) << 48;
    b |= (w_down as u64) << 52;
    b |= (clutch as u64) << 53;
    b |= (free_rev as u64) << 54;
    b
}

/// v0.4.6 pure: `"throttle=0.80 frontend_rt=0.00 accel=0.00 fly_up=0.80 ..."` for the log.
fn rev_trace_line(b: u64) -> String {
    let f = |shift: u32| ((b >> shift) & 0xff) as f32 / 100.0;
    let gear = ((b >> 48) & 0xf) as i32 - 1;
    format!(
        "throttle={:.2} frontend_rt={:.2} accel={:.2} fly_up/car_accel={:.2} context_rt={:.2} pad_rt={:.2} w={} gear={} clutch={} free_rev={}",
        f(40),
        f(0),
        f(8),
        f(16),
        f(24),
        f(32),
        (b >> 52) & 1,
        gear,
        (b >> 53) & 1,
        (b >> 54) & 1
    )
}

/// v0.4.2 pure: packs the trace flags (bit `i` = `flags[i]`).
fn clutch_trace_bits(flags: &[bool]) -> u32 {
    flags.iter().enumerate().fold(0, |acc, (i, &f)| acc | ((f as u32) << i))
}

/// v0.4.2 pure: `"pad=1 game=0 ..."` for the log (`game`: any game action of the clutch button).
fn clutch_trace_line(bits: u32) -> String {
    let mut out = String::new();
    for (i, name) in CLUTCH_TRACE_NAMES.iter().enumerate() {
        if i > 0 {
            out.push(' ');
        }
        out.push_str(name);
        out.push('=');
        out.push(if bits & (1 << i) != 0 { '1' } else { '0' });
    }
    out
}

/// Resolves the active [`ClutchMode`], temporarily forcing `Auto` while armed when enabled.
fn effective_clutch_mode(
    configured: ClutchMode,
    auto_clutch_armed: bool,
    driver_armed: bool,
) -> ClutchMode {
    if is_armed_auto_clutch_override(auto_clutch_armed, driver_armed) {
        ClutchMode::Auto
    } else {
        configured
    }
}

/// Resolves the active [`ControllerClutch`] button, returning `Off` while armed when enabled so
/// RB/R1 (shoot) and LB/L1 (aim) are neither treated as clutch nor suppressed during drive-bys.
fn effective_controller_clutch(configured: ControllerClutch, armed_block: bool) -> ControllerClutch {
    if armed_block {
        ControllerClutch::Off
    } else {
        configured
    }
}

/// v0.4.22 pure: maps an H-pattern shifter gate (`-1`=R, `0`=N, `1..=8`) to an Automatic
/// selector position when the player is in Automatic P/R/N/D/2/1 mode.
fn auto_sel_from_h_shifter(gear: i8) -> AutoSel {
    match gear {
        g if g < 0 => AutoSel::R,
        0 => AutoSel::N,
        1 => AutoSel::L1,
        2 => AutoSel::L2,
        _ => AutoSel::D,
    }
}

/// v0.4.22 pure: resolves fresh external analog clutch pedal depression (`0.0` = released,
/// `1.0` = floored). Automatically expires to `0.0` after `EXT_CLUTCH_TTL_MS` so unloading a
/// wheel mod can never leave the clutch stuck depressed.
fn ext_clutch_pedal_at(now_ms: u64, stamp_ms: u64, bits: u32) -> f32 {
    if stamp_ms == 0 || now_ms.saturating_sub(stamp_ms) > EXT_CLUTCH_TTL_MS {
        return 0.0;
    }
    let v = f32::from_bits(bits);
    if v.is_finite() { v.clamp(0.0, 1.0) } else { 0.0 }
}

fn ext_clutch_pedal_now(now_ms: u64) -> f32 {
    let stamp = HOOK_EXT_CLUTCH_MS.load(Ordering::Acquire);
    let bits = HOOK_EXT_CLUTCH_BITS.load(Ordering::Relaxed);
    ext_clutch_pedal_at(now_ms, stamp, bits)
}

/// v0.4.22 pure: converts analog clutch pedal depression (`0.0` = released, `1.0` = floored)
/// into `CTransmission::clutch` engagement (`1.0` = fully coupled, `0.0` = fully disengaged).
/// Below `EXT_CLUTCH_BITE_START` (10%) returns `1.0` (zero change for non-wheel players).
fn analog_clutch_engagement(pedal: f32) -> f32 {
    let p = if pedal.is_finite() { pedal.clamp(0.0, 1.0) } else { 0.0 };
    if p <= EXT_CLUTCH_BITE_START {
        1.0
    } else if p >= EXT_CLUTCH_DISENGAGE_THRESHOLD {
        0.0
    } else {
        let span = EXT_CLUTCH_DISENGAGE_THRESHOLD - EXT_CLUTCH_BITE_START;
        let t = ((p - EXT_CLUTCH_BITE_START) / span).clamp(0.0, 1.0);
        (1.0 - t * 0.95).clamp(0.05, 1.0)
    }
}

fn set_ext_clutch_raw(now_ms: u64, amount: f32) -> (f32, bool) {
    let p = if amount.is_finite() { amount.clamp(0.0, 1.0) } else { 0.0 };
    HOOK_EXT_CLUTCH_BITS.store(p.to_bits(), Ordering::Relaxed);
    HOOK_EXT_CLUTCH_MS.store(if p > 0.0 { now_ms.max(1) } else { 0 }, Ordering::Release);
    (analog_clutch_engagement(p), p >= EXT_CLUTCH_DISENGAGE_THRESHOLD)
}

/// Pure hold-to-clutch evaluator with `Auto-Clutch While Armed` override support.
fn is_clutch_engaged_state_with_override(
    clutch_mode: ClutchMode,
    armed_override: bool,
    now_ms: u64,
    clutch_latch_until: u64,
    shift_down: bool,
    bound_clutch_down: bool,
    ctrl_clutch_down: bool,
) -> bool {
    if armed_override {
        return false;
    }
    is_clutch_engaged_state(
        clutch_mode,
        now_ms,
        clutch_latch_until,
        shift_down,
        bound_clutch_down,
        ctrl_clutch_down,
    )
}

/// Pure hold-to-clutch evaluator:
/// - Any key explicitly bound to the `clutch` action or an active controller clutch button
///   works in BOTH Auto and Manual Clutch modes while physically held down (true hold-to-clutch).
/// - Left/Right Shift always acts as hold-to-clutch in Manual Clutch mode.
/// - `clutch_latch_until` provides a brief tap-to-clutch fallback.
fn is_clutch_engaged_state(
    clutch_mode: ClutchMode,
    now_ms: u64,
    clutch_latch_until: u64,
    shift_down: bool,
    bound_clutch_down: bool,
    ctrl_clutch_down: bool,
) -> bool {
    if bound_clutch_down || ctrl_clutch_down {
        return true;
    }
    if now_ms < clutch_latch_until {
        return true;
    }
    clutch_mode == ClutchMode::Manual && shift_down
}

/// Global shift cooldown (`SHIFT_DEBOUNCE_MS = 45`) shared by keyboard actions, keyboard presets,
/// controller presets, and Shift-bypass so rapid multi-gear downshifting & upshifting feel
/// instant while still blocking same-frame / key-bounce double shifts.
fn can_shift_now(now_ms: u64, last_shift_ms: u64) -> bool {
    last_shift_ms == 0 || now_ms.saturating_sub(last_shift_ms) >= SHIFT_DEBOUNCE_MS
}

/// Resolves safe `(eff_idle, eff_max)` engine speed bounds (rad/s) for the active vehicle.
///
/// Prefers `trans_max` / `trans_idle` (passed directly by GTA VI's `VehicleEngineComponent::Update`
/// into `CTransmission::Update`, reflecting that specific vehicle's actual rev-limiter / shift
/// ceiling) over the raw `CEngine` fields (`+0x70`/`+0x74`), which can diverge on low-rev trucks
/// or high-rev sports cars/bikes.
fn resolve_engine_omega_bounds(
    eng_idle_raw: f32,
    eng_max: f32,
    trans_idle: f32,
    trans_max: f32,
) -> Option<(f32, f32)> {
    let eff_max = if trans_max.is_finite() && (10.0..=2500.0).contains(&trans_max) {
        trans_max
    } else if eng_max.is_finite() && (10.0..=2500.0).contains(&eng_max) {
        eng_max
    } else {
        return None;
    };
    let eff_idle = if trans_idle.is_finite() && trans_idle > 1.0 && trans_idle < eff_max * 0.5 {
        trans_idle.clamp(300.0 / RAD_S_TO_RPM, eff_max * 0.5)
    } else if eng_idle_raw.is_finite() && eng_idle_raw > 1.0 {
        eng_idle_raw.clamp(300.0 / RAD_S_TO_RPM, eff_max * 0.5)
    } else {
        DEFAULT_IDLE_RPM / RAD_S_TO_RPM
    };
    if eff_max > eff_idle + 1.0 {
        Some((eff_idle, eff_max))
    } else {
        None
    }
}

/// Computes per-vehicle normalized tachometer telemetry `(tach_ratio, rpm_val, redline_rpm, next_peak)`.
///
/// Normalizes `cur_omega` against the driven vehicle's true rev-limiter / hard-cut ceiling:
/// - Prefers `CTransmission::Update`'s live per-vehicle `trans_max` over raw `CEngine + 0x70`.
/// - Expands cleanly via per-vehicle `observed_peak_omega` (reset on vehicle change) if the engine
///   revs slightly above `trans_max` in manual mode, so `trans_max` lands cleanly in the `0.86..0.95`
///   visual redline zone and hard cut lands at `1.00`.
fn compute_tach_telemetry(
    cur_omega: f32,
    eng_idle: f32,
    eng_max: f32,
    trans_idle: f32,
    trans_max: f32,
    observed_peak_omega: f32,
) -> Option<(f32, f32, f32, f32)> {
    if !cur_omega.is_finite() {
        return None;
    }
    let (_eff_idle, base_max) = resolve_engine_omega_bounds(eng_idle, eng_max, trans_idle, trans_max)?;
    let prev_peak = if observed_peak_omega.is_finite() && (10.0..=2500.0).contains(&observed_peak_omega) {
        observed_peak_omega
    } else {
        0.0
    };
    let max_plausible_peak = (base_max * 1.65).min(2500.0);
    let next_peak = if cur_omega > base_max && cur_omega <= max_plausible_peak {
        prev_peak.max(cur_omega)
    } else {
        prev_peak
    };
    let eff_hard_max = base_max.max(next_peak);
    let tach_ratio = if cur_omega <= 0.0 {
        0.0
    } else {
        (cur_omega / eff_hard_max).clamp(0.0, 1.0)
    };
    let rpm_val = (cur_omega * RAD_S_TO_RPM).clamp(0.0, 20_000.0);
    let redline_rpm = (eff_hard_max * RAD_S_TO_RPM).clamp(2_000.0, 20_000.0);
    Some((tach_ratio, rpm_val, redline_rpm, next_peak))
}

/// Resolves `(shift_up_down, shift_down_down)` for the active [`ControllerPreset`] by combining
/// live XInput hardware button bits with GTA VI's control-action state (`INPUT_FRONTEND_*` and
/// in-vehicle gameplay fallbacks).
fn resolve_controller_shift_inputs(
    preset: ControllerPreset,
    xinput_buttons: u16,
    game_up: bool,
    game_down: bool,
) -> (bool, bool) {
    match preset {
        ControllerPreset::Off => (false, false),
        ControllerPreset::CircleSquare => (
            (xinput_buttons & XINPUT_B) != 0 || game_up,
            (xinput_buttons & XINPUT_X) != 0 || game_down,
        ),
        ControllerPreset::LbRb => (
            (xinput_buttons & XINPUT_RB) != 0 || game_up,
            (xinput_buttons & XINPUT_LB) != 0 || game_down,
        ),
        ControllerPreset::DpadUpDown => (
            (xinput_buttons & XINPUT_DPAD_UP) != 0 || game_up,
            (xinput_buttons & XINPUT_DPAD_DOWN) != 0 || game_down,
        ),
    }
}

/// Resolves whether the configured [`ControllerClutch`] button is currently held down.
fn resolve_controller_clutch_input(
    clutch: ControllerClutch,
    xinput_buttons: u16,
    game_down: bool,
) -> bool {
    match clutch {
        ControllerClutch::Off => false,
        ControllerClutch::LbL1 => (xinput_buttons & XINPUT_LB) != 0 || game_down,
        ControllerClutch::RbR1 => (xinput_buttons & XINPUT_RB) != 0 || game_down,
    }
}

/// Every game action R2 / RT drives in a car, for the free-rev throttle.
const THROTTLE_CONTROLS: [Control; 5] = [
    CTRL_FRONTEND_RT,
    CTRL_VEH_ACCELERATE,
    CTRL_VEH_FLY_THROTTLE_UP,
    CTRL_CONTEXT_RT,
    CTRL_VEH_CAR_ACCELERATE,
];

/// v0.4.6 pure: the throttle the game reports, as the highest value of [`THROTTLE_CONTROLS`].
/// While the mod disables `INPUT_VEH_ACCELERATE` (Neutral / clutch in, so the car never creeps)
/// that action reads 0; before 0.4.6 a native DualSense (no XInput trigger) then had no throttle
/// at all, so the engine did not free-rev.
fn game_throttle_value(read: impl Fn(Control) -> f32) -> f32 {
    THROTTLE_CONTROLS
        .iter()
        .map(|&c| read(c))
        .fold(0.0f32, f32::max)
        .clamp(0.0, 1.0)
}

/// Combines GTA VI's `INPUT_VEH_ACCELERATE` value (read before disabling) with direct hardware
/// gas-pedal inputs (`W` key and XInput `RT`) so unloaded flywheel free-revving works smoothly
/// even while `INPUT_VEH_ACCELERATE` is disabled in Neutral / Clutch!
fn resolve_free_rev_throttle(ctrl_throttle: f32, w_down: bool, xinput_rt: f32) -> f32 {
    let hw_w = if w_down { 1.0 } else { 0.0 };
    ctrl_throttle
        .clamp(0.0, 1.0)
        .max(hw_w)
        .max(xinput_rt.clamp(0.0, 1.0))
}

/// Computes supplemental rolling + aerodynamic + uphill-gravity coast-down deceleration
/// (m/s, >= 0.0) while disengaged in Neutral (`N`) or with Clutch held on flat/uphill ground
/// (`travel_z >= -0.02`).
///
/// Why this runs for BOTH throttle-held and throttle-released coasting:
/// 1. Disengaging the clutch (`clutch = 0.0`) removes GTA VI's built-in drivetrain/engine drag,
///    leaving very little base tire rolling resistance unless we enforce natural coast-down.
/// 2. Even with `INPUT_VEH_ACCELERATE` disabled, `KEY_THROTTLE = 0.0`, and `CEngine::omega`
///    isolated around `CTransmission::Update`, GTA VI's post-update automatic-gearbox / torque-
///    converter physics can leak residual creep torque while free-revving in motion or on hills.
/// 3. On an incline (`travel_z > 0.01`, climbing uphill), real gravity decelerates the car by
///    `9.81 * travel_z` (`g * sin(theta)`) on top of rolling & aerodynamic drag so leaked torque
///    can NEVER climb an incline or creep forward from a stop!
///
/// Tracking signed `actual_drop = prev_abs - abs_speed` (without clamping away negative drops)
/// cancels any leaked acceleration so holding throttle in Neutral/Clutch ALWAYS coasts down at
/// the exact natural rate (flat or uphill), while preserving downhill gravity roll
/// (`travel_z < -0.02`), braking, handbrake, and sudden external collision impulses.
fn compute_disengaged_coast_decel(
    fwd_speed: f32,
    fwd_z: f32,
    brake_in: f32,
    handbrake: bool,
    prev_speed: Option<f32>,
    dt: f32,
) -> f32 {
    if brake_in >= 0.05 || handbrake || dt <= 0.0 {
        return 0.0;
    }
    let abs_speed = fwd_speed.abs();
    if abs_speed < 0.01 {
        return 0.0;
    }
    let sign = if fwd_speed >= 0.0 { 1.0 } else { -1.0 };
    let travel_z = sign * fwd_z;
    if travel_z < -0.02 {
        // Rolling downhill along current direction of travel: preserve natural gravity roll.
        return 0.0;
    }
    // Natural rolling resistance + aerodynamic drag (~1.15 m/s² base + 0.025*v) PLUS exact
    // uphill gravity component (`9.81 * sin(theta)`) whenever climbing an incline (`travel_z > 0.01`).
    // Flat ground: ~3.3 mph/s at 30 mph, ~4.1 mph/s at 60 mph.
    // Uphill (10% grade): +0.98 m/s² extra gravity decel -> impossible to climb in Neutral/Clutch!
    let rolling_drag = 1.15 + 0.025 * abs_speed;
    let uphill_gravity = if travel_z > 0.01 {
        9.81 * travel_z.min(1.0)
    } else {
        0.0
    };
    let expected_drop = (rolling_drag + uphill_gravity) * dt;
    let actual_drop = match prev_speed {
        Some(prev) if prev.signum() == sign || prev.abs() < 0.1 => {
            let delta = prev.abs() - abs_speed;
            // Preserve sudden external collision impulses while still canceling sustained leaked
            // drive torque across longer ~200-350 ms home-thread ticks.
            let collision_jump = 2.5_f32.max(15.0 * dt);
            if delta < -collision_jump {
                0.0
            } else {
                delta
            }
        }
        _ => 0.0,
    };
    let deficit = (expected_drop - actual_drop).max(0.0);
    deficit.min(abs_speed)
}

/// Evaluates one controller shift button on the current tick:
/// - `shift_edge`: fires INSTANTLY on frame 0 (`elapsed_ms == 0`) of a button press (`is_down && !prev_down`),
///   subject only to `!action_shifted && can_shift_now(now_ms, last_shift_ms)`. NEVER delayed by 300 ms!
/// - `suppress_conflict`: stays `true` continuously while idle AND during `< 300 ms` taps,
///   releasing ONLY once the button is held continuously for `>= CTRL_HOLD_PASSTHROUGH_MS` (300 ms).
fn step_controller_shift_button(
    is_down: bool,
    prev_down: &mut bool,
    down_since_ms: &mut u64,
    now_ms: u64,
    action_shifted: bool,
    last_shift_ms: u64,
) -> (bool, bool) {
    if is_down {
        if *down_since_ms == 0 {
            *down_since_ms = now_ms;
        }
    } else {
        *down_since_ms = 0;
    }
    let can_shift = !action_shifted && can_shift_now(now_ms, last_shift_ms);
    let shift_edge = can_shift && is_down && !*prev_down;
    *prev_down = is_down;
    let suppress_conflict = should_suppress_hold_conflict(is_down, *down_since_ms, now_ms);
    (shift_edge, suppress_conflict)
}

/// Returns `true` when conflicting in-vehicle actions (melee, cinematic cam, weapon switch, duck,
/// etc.) bound to a shift button should be suppressed: continuously while idle (`!is_down`) AND
/// during short taps (`< CTRL_HOLD_PASSTHROUGH_MS`), releasing ONLY once held continuously for
/// `>= CTRL_HOLD_PASSTHROUGH_MS` (300 ms).
///
/// Continuous suppression while idle ensures frame 0 of a shift tap can NEVER slip past our tick
/// loop and trigger an unintended in-car melee attack!
fn should_suppress_hold_conflict(is_down: bool, down_since_ms: u64, now_ms: u64) -> bool {
    if !is_down || down_since_ms == 0 {
        return true;
    }
    now_ms.saturating_sub(down_since_ms) < CTRL_HOLD_PASSTHROUGH_MS
}

/// Returns `true` when a keyboard shift key can overlap with GTA VI's in-car melee or other
/// vehicle gameplay controls (so short taps should suppress those actions while holds >= 300 ms
/// pass through cleanly).
fn key_conflicts_with_in_car_melee(k: Key) -> bool {
    matches!(
        k,
        Key::R
            | Key::F
            | Key::Q
            | Key::E
            | Key::H
            | Key::X
            | Key::C
            | Key::V
            | Key::G
            | Key::Z
            | Key::B
            | Key::Tab
            | Key::Space
    )
}

/// Disables all GTA VI in-car melee controls (`also_related = false` so `INPUT_FRONTEND_*`
/// remains readable on native DualSense controllers) for the current input update.
fn disable_in_car_melee(g: &Game<'_>, armed: bool) {
    controls::disable(g, CTRL_VEH_MELEE_HOLD);
    controls::disable(g, CTRL_VEH_MELEE_LEFT);
    controls::disable(g, CTRL_VEH_MELEE_RIGHT);
    if !armed {
        controls::disable(g, CTRL_VEH_PASSENGER_ATTACK);
    }
    controls::disable(g, CTRL_MELEE_ATTACK);
    controls::disable(g, CTRL_MELEE_ATTACK_LIGHT);
    controls::disable(g, CTRL_MELEE_ATTACK_HEAVY);
    controls::disable(g, CTRL_MELEE_ATTACK_ALTERNATE);
}

/// Disables key-specific in-vehicle gameplay actions that conflict with a keyboard shift key
/// during the `< 300 ms` hold-passthrough window.
fn disable_key_specific_conflicts(g: &Game<'_>, k: Key, armed: bool) {
    match k {
        Key::R => {
            controls::disable_with_related(g, CTRL_VEH_CIN_CAM);
            if !armed {
                controls::disable_with_related(g, CTRL_RELOAD);
            }
        }
        Key::H => {
            controls::disable_with_related(g, CTRL_VEH_HEADLIGHT);
            controls::disable_with_related(g, CTRL_VEH_ROOF);
        }
        Key::X => {
            controls::disable_with_related(g, CTRL_VEH_DUCK);
            controls::disable_with_related(g, CTRL_VEH_HEADLIGHT);
        }
        Key::Q => {
            controls::disable_with_related(g, CTRL_VEH_RADIO_WHEEL);
            controls::disable_with_related(g, CTRL_VEH_PREV_RADIO);
        }
        Key::E => {
            controls::disable_with_related(g, CTRL_VEH_HORN);
            controls::disable_with_related(g, CTRL_VEH_NEXT_RADIO);
            controls::disable_with_related(g, CTRL_VEH_HEADLIGHT);
        }
        Key::F => {
            controls::disable_with_related(g, CTRL_VEH_EXIT);
        }
        Key::Tab => {
            controls::disable_with_related(g, CTRL_VEH_SELECT_NEXT_WEAPON);
            controls::disable_with_related(g, CTRL_VEH_SELECT_PREV_WEAPON);
        }
        _ => {}
    }
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum ForwardChannelPlan {
    /// Pass native inputs straight through (`CTRL_OVERRIDE_OFF`).
    PassThrough,
    /// Burnout: BOTH throttle & brake held together in a forward gear (`throttle > 0.1 && brake > 0.1`).
    /// Explicitly pass BOTH channels so GTA VI's native burnout physics spin the rear tires!
    Burnout { throttle: f32, brake: f32 },
    /// Stopped + brake ONLY (`brake > 0.05 && throttle <= 0.1 && fwd_speed <= 0.5`):
    /// zero throttle so GTA VI's arcade auto-reverse never triggers in a forward gear.
    PreventAutoReverse { brake: f32 },
    /// Punchy fuel-cut pulse at redline (cuts throttle only, preserves brake).
    RevLimiterCut,
}

/// Resolves the forward-gear (`gear >= 1`) channel override plan.
fn compute_forward_channel_plan(
    throttle_in: f32,
    brake_in: f32,
    fwd_speed: f32,
    rev_limiter: bool,
    rpm_ratio: f32,
    rev_bounce_phase: &mut u64,
    dt_ms: u64,
) -> ForwardChannelPlan {
    let t_in = throttle_in.clamp(0.0, 1.0);
    let b_in = brake_in.clamp(0.0, 1.0);

    // 1. Burnout: holding BOTH throttle and brake in a forward gear passes BOTH cleanly!
    if t_in > 0.1 && b_in > 0.1 {
        return ForwardChannelPlan::Burnout {
            throttle: t_in,
            brake: b_in,
        };
    }

    // 2. Stopped + brake ONLY: prevent GTA VI's arcade auto-reverse in a forward gear.
    if b_in > 0.05 && fwd_speed <= 0.5 {
        return ForwardChannelPlan::PreventAutoReverse { brake: b_in };
    }

    // 3. Optional punchy fuel-cut pulse at the car's REAL redline!
    if rev_limiter && rpm_ratio >= 0.965 && t_in > 0.05 {
        *rev_bounce_phase = rev_bounce_phase.wrapping_add(dt_ms);
        if (*rev_bounce_phase / 55) % 2 == 0 {
            return ForwardChannelPlan::RevLimiterCut;
        }
    }

    ForwardChannelPlan::PassThrough
}

/// Extracts plain (unmodified) keys from a binding list that do NOT already have a matching
/// `Shift+<key>` chord in the same binding list.
///
/// Default bindings like `[PageUp, Shift+PageUp]` return an empty list (handled natively by
/// VIper `Hotkeys` with zero bypass duplication), while user-rebound plain keys like `[E]`
/// return `[Key::E]` so holding Left Shift (manual clutch) + pressing `E` still shifts cleanly.
fn extract_shift_bypass_keys(chords: &[Chord]) -> Vec<Key> {
    let mut out = Vec::new();
    for c in chords {
        if c.shift || c.ctrl || c.alt {
            continue;
        }
        let has_shift_chord = chords
            .iter()
            .any(|other| other.key == c.key && other.shift && !other.ctrl && !other.alt);
        if !has_shift_chord && !out.contains(&c.key) {
            out.push(c.key);
        }
    }
    out
}

/// Pure edge-detector for shifting while `Shift` (built-in clutch key) is held.
///
/// VIper's `Hotkeys` requires exact modifier matching, so a user-rebound `shift_up = "E"` won't
/// fire through `Hotkeys` while Left Shift is held. This bypass detects the rising edge of a
/// non-Shift-chorded base key while `Shift` is held, skipping if an action already shifted on
/// this tick and enforcing `SHIFT_DEBOUNCE_MS` against `last_shift_ms`.
fn should_trigger_shift_bypass(
    shift_down: bool,
    key_down: bool,
    prev_key_down: bool,
    action_shifted_this_tick: bool,
    now_ms: u64,
    last_shift_ms: u64,
) -> bool {
    !action_shifted_this_tick
        && shift_down
        && key_down
        && !prev_key_down
        && can_shift_now(now_ms, last_shift_ms)
}

/// Returns whether an automatic brief throttle cut should be armed on a gear shift.
fn should_apply_shift_cut(was_upshift: bool, shift_throttle_cut: bool) -> bool {
    was_upshift && shift_throttle_cut
}

/// Returns whether the automatic shift-time throttle cut window is currently active.
fn is_shift_cut_active(now_ms: u64, shift_cut_until_ms: u64, shift_throttle_cut: bool) -> bool {
    shift_throttle_cut && now_ms < shift_cut_until_ms
}

/// Returns whether the drivetrain should be decoupled (`HOOK_MODE_DISENGAGED`).
///
/// Neutral (`gear == 0`) and manual Clutch hold (`clutch_held`) ALWAYS decouple the drivetrain,
/// independent of `Shift Throttle Cut`. Only automatic shift-time cut depends on `in_shift_cut`.
fn should_disengage_drivetrain(gear: i8, clutch_held: bool, in_shift_cut: bool) -> bool {
    gear == 0 || clutch_held || in_shift_cut
}

/// Computes `(throttle_chan, brake_chan)` while disengaged (Neutral, clutch held, or brief upshift
/// cut).
///
/// ALWAYS outputs `Some(0.0)` for `KEY_THROTTLE`, even with the pedal down (0.3.x behaviour,
/// restored in v0.4.1). v0.4.0 passed the real pedal here on the assumption that the open clutch
/// (`clutch = 0`, `slipping = 1`) keeps wheel torque at zero, but players saw the car creep
/// forward on throttle in Neutral. The open clutch is not a guaranteed decouple:
/// `CTransmission_ComputeWheelTorque` (0x145199630) only takes the clutch-limited
/// `CTransmission_ComputeDriveTorque` path for transmission types 1/2 (`+0x50`); type 4 computes
/// wheel torque directly without the clutch, and types 0/3 use other solvers. So the channel stays
/// at `0.0` and free-revving RPM/audio is driven directly on `CEngine` by `step_free_rev_omega`
/// inside `hooked_transmission_update`.
/// Braking passes through so the vehicle slows/stops normally and coasts freely off the brake.
fn compute_neutral_channels(
    _throttle_in: f32,
    brake_in: f32,
    in_shift_cut: bool,
    gear: i8,
    clutch_held: bool,
) -> (Option<f32>, Option<f32>) {
    if in_shift_cut && gear != 0 && !clutch_held {
        // Brief throttle cut during upshift for crisp shift feel.
        let b = if brake_in > 0.05 {
            Some(brake_in.clamp(0.0, 1.0))
        } else {
            None
        };
        return (Some(0.0), b);
    }

    let b = if brake_in > 0.05 {
        brake_in.clamp(0.0, 1.0)
    } else {
        0.0
    };
    (Some(0.0), Some(b))
}

/// Unloaded flywheel engine-speed model for true free-revving in Neutral & while Clutch is held.
///
/// Runs synchronously on every physics sub-step inside `hooked_transmission_update` while
/// `KEY_THROTTLE` is forced to `0.0`:
/// - When `free_rev_throttle > 0.05`: spins `CEngine::omega` smoothly up toward
///   `idle_omega + free_rev_throttle * (max_omega - idle_omega)` (~0.35 s from idle to redline),
///   with a crisp rev-limiter bounce at `max_omega` when `rev_limiter` is enabled.
/// - When `free_rev_throttle <= 0.05`: decays `CEngine::omega` smoothly back down toward
///   `idle_omega` (~1.1 s flywheel rundown).
#[allow(clippy::too_many_arguments)]
fn step_free_rev_omega(
    cur_omega: f32,
    idle_omega: f32,
    max_omega: f32,
    free_rev_throttle: f32,
    dt: f32,
    rev_limiter: bool,
    bounce_phase_ms: &mut u64,
    dt_ms: u64,
) -> f32 {
    if !cur_omega.is_finite()
        || !idle_omega.is_finite()
        || !max_omega.is_finite()
        || max_omega <= idle_omega + 1.0
        || dt <= 0.0
    {
        return cur_omega;
    }

    let t = free_rev_throttle.clamp(0.0, 1.0);
    let span = max_omega - idle_omega;
    let rev_up_rate = (span / 0.35).max(150.0);
    let decay_rate = (span / 1.1).max(60.0);

    if t > 0.05 {
        let target = idle_omega + t * span;
        let limiter_threshold = max_omega * 0.965;
        if rev_limiter && target >= limiter_threshold && cur_omega >= limiter_threshold {
            *bounce_phase_ms = bounce_phase_ms.wrapping_add(dt_ms);
            if (*bounce_phase_ms / 55) % 2 == 0 {
                // Crisp fuel-cut dip off redline
                return (cur_omega - decay_rate * 1.5 * dt).max(max_omega * 0.935);
            } else {
                // Snap back up to redline
                return (cur_omega + rev_up_rate * dt).min(max_omega);
            }
        }
        *bounce_phase_ms = 0;
        if cur_omega < target {
            let rate = rev_up_rate * (0.45 + 0.55 * t);
            (cur_omega + rate * dt).min(target)
        } else {
            (cur_omega - decay_rate * dt).max(target)
        }
    } else {
        *bounce_phase_ms = 0;
        if cur_omega > idle_omega {
            (cur_omega - decay_rate * dt).max(idle_omega)
        } else {
            (cur_omega + decay_rate * dt).min(idle_omega)
        }
    }
}

/// Computes `(cmd_throttle, cmd_brake)` in Reverse gear (`R`).
///
/// Both values are ALWAYS written to `VehicleControlComponent` (`Some(cmd_throttle)` and
/// `Some(cmd_brake)`): explicitly writing `cmd_brake = 0.0` when `S`/`LT` is not pressed
/// overrides GTA VI's arcade "W while reversing = apply brakes" logic so Reverse never
/// fights the wheel brakes!
fn compute_reverse_channels(
    throttle_in: f32,
    brake_in: f32,
    fwd_speed: f32,
    rev_limiter: bool,
    rpm_ratio: f32,
    rev_bounce_phase: &mut u64,
    dt_ms: u64,
) -> (f32, f32) {
    let t_in = throttle_in.clamp(0.0, 1.0);
    let b_in = if brake_in > 0.05 {
        brake_in.clamp(0.0, 1.0)
    } else {
        0.0
    };

    // 1. Reverse burnout: holding BOTH throttle and brake in Reverse (`gear == -1`)
    // passes BOTH channels `(-t_in, b_in)` so GTA VI's native burnout physics spin the tires!
    if t_in > 0.1 && b_in > 0.1 {
        return (-t_in, b_in);
    }

    // 2. Brake pedal ONLY pressed in Reverse: brake cleanly (never auto-accelerate backward).
    if b_in > 0.0 {
        return (0.0, b_in);
    }

    // 3. Still rolling forward while in R and player presses W: brake smoothly before reversing.
    if fwd_speed > 0.5 && t_in > 0.05 {
        return (0.0, t_in);
    }

    // 4. Driving or coasting in Reverse: wheel brakes explicitly released (`0.0`).
    let mut cmd_throttle = if t_in > 0.02 { -t_in } else { 0.0 };
    if rev_limiter && rpm_ratio >= 0.965 && t_in > 0.05 {
        *rev_bounce_phase = rev_bounce_phase.wrapping_add(dt_ms);
        if (*rev_bounce_phase / 55) % 2 == 0 {
            cmd_throttle = 0.0;
        }
    }
    (cmd_throttle, 0.0)
}

/// Returns `true` when the vehicle is airborne or flipped so engine braking, clutch creep,
/// and launch bite impulses never fire mid-air.
fn is_vehicle_airborne(
    up_z: f32,
    pos_z: f32,
    ground_z: Option<f32>,
    vel_z: f32,
    fwd_z: f32,
    fwd_speed: f32,
) -> bool {
    if up_z < 0.35 {
        return true;
    }
    if let Some(gz) = ground_z {
        if pos_z - gz > 1.8 {
            return true;
        }
    }
    vel_z.abs() > 6.0 && (vel_z - fwd_z * fwd_speed).abs() > 4.0
}

/// Computes realistic high-RPM engine braking longitudinal deceleration (`>= 0.0`, m/s)
/// when coupled in a forward gear (`gear >= 1`) off-throttle, including a ~600 ms
/// compression-braking surge right after a high-RPM downshift.
///
/// Never reverses direction or slows the vehicle below `ENGINE_BRAKE_MIN_SPEED` (2.0 m/s).
#[allow(clippy::too_many_arguments)]
fn compute_engine_braking_decel(
    mode: EngineBrakingMode,
    gear: i8,
    rpm: f32,
    idle_rpm: f32,
    redline_rpm: f32,
    fwd_speed: f32,
    throttle_in: f32,
    brake_in: f32,
    handbrake: bool,
    airborne: bool,
    downshift_surge_frac: f32,
    dt: f32,
) -> f32 {
    if mode == EngineBrakingMode::Off
        || gear < 1
        || throttle_in >= 0.05
        || brake_in >= 0.05
        || handbrake
        || airborne
        || fwd_speed <= ENGINE_BRAKE_MIN_SPEED
        || dt <= 0.0
    {
        return 0.0;
    }

    let rpm_span = (redline_rpm - idle_rpm).max(1.0);
    let rpm_norm = ((rpm - idle_rpm) / rpm_span).clamp(0.0, 1.2);
    if rpm_norm <= 0.15 {
        return 0.0;
    }
    let x = ((rpm_norm - 0.15) / 0.85).clamp(0.0, 1.2);
    let rpm_curve = x * (0.35 + 0.65 * x);

    let gear_mult = match gear {
        1 => 1.00,
        2 => 0.78,
        3 => 0.56,
        4 => 0.36,
        5 => 0.22,
        _ => 0.14,
    };

    let surge_mult = if downshift_surge_frac > 0.0 && rpm_norm > 0.35 {
        1.0 + 0.45 * downshift_surge_frac.clamp(0.0, 1.0)
    } else {
        1.0
    };

    let accel = (mode.base_peak_decel() * rpm_curve * gear_mult * surge_mult).min(mode.max_decel());
    let max_drop = (fwd_speed - ENGINE_BRAKE_MIN_SPEED).max(0.0);
    (accel * dt).min(max_drop).min(fwd_speed * 0.25)
}

/// Computes smooth drivetrain `KEY_THROTTLE` creep value for real wheel-turning clutch creep
/// at 60 Hz (`VehicleControl_SetChannel` + `CTransmission::Update`):
/// - Strength levels (`ClutchCreepMode`):
///   - `Off`: `0.0`
///   - `Gentle`: `0.05..=0.10` throttle, cap `1.0 m/s` (3.6 km/h) in 1st / `0.75 m/s` in Reverse
///   - `Normal` (default): `0.075..=0.145` throttle, cap `1.35 m/s` (4.9 km/h) in 1st / `1.0 m/s` in Reverse
///   - `Strong`: `0.10..=0.22` throttle, cap `1.9 m/s` (6.8 km/h) in 1st / `1.4 m/s` in Reverse
/// - Scales gently down on uphill slopes and disables on extreme grades (> 30%).
/// - Returns `0.0` whenever `Off`, in Neutral or 2nd+ gear, throttle >= 0.03, brake >= 0.05,
///   handbrake pressed, airborne, stalled, or already at/above target creep speed.
#[allow(clippy::too_many_arguments)]
fn compute_clutch_creep_throttle(
    mode: ClutchCreepMode,
    gear: i8,
    fwd_speed: f32,
    fwd_z: f32,
    throttle_in: f32,
    brake_in: f32,
    handbrake: bool,
    airborne: bool,
    stalled: bool,
) -> f32 {
    if mode == ClutchCreepMode::Off
        || (gear != 1 && gear != -1)
        || throttle_in >= 0.03
        || brake_in >= 0.05
        || handbrake
        || airborne
        || stalled
        || !fwd_speed.is_finite()
        || !fwd_z.is_finite()
    {
        return 0.0;
    }

    let dir = if gear == 1 { 1.0 } else { -1.0 };
    let base_target = if gear == 1 {
        mode.first_gear_speed()
    } else {
        mode.reverse_gear_speed()
    };
    let travel_z = dir * fwd_z;
    if travel_z > 0.30 {
        return 0.0;
    }
    let slope_scale = if travel_z > 0.02 {
        (1.0 - (travel_z - 0.02) * 3.5).clamp(0.15, 1.0)
    } else {
        1.0
    };
    let target = base_target * slope_scale;
    let signed_speed = dir * fwd_speed;
    if signed_speed >= target {
        return 0.0;
    }
    let deficit_frac = ((target - signed_speed) / target).clamp(0.0, 1.0);
    let (min_t, max_t) = mode.throttle_range();
    let mag = (min_t + (max_t - min_t) * deficit_frac).clamp(min_t, max_t);
    dir * mag
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum InstantHandbackAction {
    /// Clear any lingering disengaged/burnout override and pass native throttle/brake through.
    ClearToPassThrough { eff_throttle: f32 },
    /// Immediately engage full launch drivetrain throttle with zero brake on frame 0 (< 16 ms).
    LaunchDrive {
        cmd_throttle: f32,
        cmd_brake: f32,
        eff_throttle: f32,
        arm_launch: bool,
        launch_rev_ratio: f32,
        launch_dir: i8,
    },
    /// Normal Reverse gear handback (negative throttle, explicit brake).
    ReverseDrive {
        cmd_throttle: f32,
        cmd_brake: f32,
        eff_throttle: f32,
    },
}

/// Resolves the immediate frame-0 (< 16 ms) 60 Hz channel & launch-bite handback whenever the
/// player releases the clutch, shifts `N -> 1st/R`, or releases the brake from a burnout.
///
/// Clearing the stale disengaged `KEY_THROTTLE = 0.0` (350 ms TTL) or burnout `KEY_BRAKE = 1.0`
/// override directly on frame 0 eliminates the ~250 ms home-thread hesitation completely!
#[allow(clippy::too_many_arguments)]
fn resolve_instant_engagement_handback(
    is_reverse: bool,
    is_launch_gear: bool,
    launch_mode: LaunchBiteMode,
    rev_ratio: f32,
    rev_fresh: bool,
    throttle_in: f32,
    brake_in: f32,
    fwd_speed: f32,
    handbrake: bool,
    airborne: bool,
) -> InstantHandbackAction {
    let t_in = throttle_in.clamp(0.0, 1.0);
    let b_in = if brake_in > 0.05 {
        brake_in.clamp(0.0, 1.0)
    } else {
        0.0
    };

    let should_launch = launch_mode != LaunchBiteMode::Off
        && is_launch_gear
        && !airborne
        && !handbrake
        && b_in < 0.08
        && t_in >= 0.10
        && rev_fresh
        && rev_ratio.is_finite()
        && rev_ratio >= LAUNCH_REV_THRESHOLD;

    if should_launch {
        let launch_dir: i8 = if is_reverse { -1 } else { 1 };
        let drive_mag = t_in.max(0.95).clamp(0.0, 1.0);
        let signed_t = if is_reverse { -drive_mag } else { drive_mag };
        return InstantHandbackAction::LaunchDrive {
            cmd_throttle: signed_t,
            cmd_brake: 0.0,
            eff_throttle: signed_t,
            arm_launch: true,
            launch_rev_ratio: rev_ratio.clamp(0.0, 1.0),
            launch_dir,
        };
    }

    if is_reverse {
        let (cmd_t, cmd_b) = if t_in > 0.1 && b_in > 0.1 {
            (-t_in, b_in)
        } else if b_in > 0.0 {
            (0.0, b_in)
        } else if fwd_speed > 0.5 && t_in > 0.05 {
            (0.0, t_in)
        } else {
            (if t_in > 0.02 { -t_in } else { 0.0 }, 0.0)
        };
        return InstantHandbackAction::ReverseDrive {
            cmd_throttle: cmd_t,
            cmd_brake: cmd_b,
            eff_throttle: cmd_t,
        };
    }

    InstantHandbackAction::ClearToPassThrough { eff_throttle: t_in }
}

/// Computes the minimum `CEngine::omega` floor preserved during a Launch Bite window so
/// clutch-drop, `N -> 1st/R`, and burnout-release launches never bog down to 0 RPM.
fn compute_launch_omega_floor(
    idle_omega: f32,
    max_omega: f32,
    launch_rev_ratio: f32,
    remaining_frac: f32,
) -> f32 {
    if !idle_omega.is_finite() || !max_omega.is_finite() || max_omega <= idle_omega + 1.0 {
        return idle_omega;
    }
    let rev = launch_rev_ratio.clamp(0.0, 1.0);
    let rem = remaining_frac.clamp(0.0, 1.0);
    let hold_ratio = rev * (0.35 + 0.47 * rem);
    idle_omega + hold_ratio * (max_omega - idle_omega)
}

/// Computes the decaying longitudinal launch-bite velocity impulse (`>= 0.0`, m/s) along the
/// engaged gear's travel direction (`+fwd` in 1st, `-fwd` in Reverse).
///
/// Scales cleanly with `launch_rev_ratio * throttle_in`, tapers smoothly over the bite window
/// and as wheel speed catches up to gear speed, and caps safely so it never teleports.
fn compute_launch_bite_dv(
    mode: LaunchBiteMode,
    launch_rev_ratio: f32,
    throttle_in: f32,
    remaining_frac: f32,
    signed_speed: f32,
    is_reverse: bool,
    dt: f32,
) -> f32 {
    if mode == LaunchBiteMode::Off
        || launch_rev_ratio < LAUNCH_REV_THRESHOLD
        || throttle_in < 0.10
        || remaining_frac <= 0.0
        || dt <= 0.0
    {
        return 0.0;
    }
    let catchup_speed = if is_reverse { 9.5 } else { 16.0 };
    let spd = signed_speed.max(0.0);
    let speed_taper = (1.0 - spd / catchup_speed).clamp(0.0, 1.0);
    if speed_taper <= 0.0 {
        return 0.0;
    }
    let rem = remaining_frac.clamp(0.0, 1.0);
    let time_taper = rem * (0.4 + 0.6 * rem);
    let accel = mode.peak_accel()
        * launch_rev_ratio.clamp(0.0, 1.0)
        * throttle_in.clamp(0.0, 1.0)
        * time_taper
        * speed_taper;
    (accel * dt).min((catchup_speed - spd).max(0.0)).min(2.0)
}

// ---------------------------------------------------------------------------
// Core 60 Hz simulation & HUD tick
// ---------------------------------------------------------------------------

/// v0.4.2 home-thread upkeep: logs each new clutch press traced by the 60 Hz poller, and checks
/// every [`PS_NAMES_CHECK_MS`] whether a PlayStation controller mod runs (button names).
/// v0.4.10: `smoke load=` line about once a second while the roll-coal smoke has something to do
/// for the player's car (a fresh load estimate and either some load or some smoke).
fn log_smoke_load(now: u64) {
    let roll = ROLL_COAL_MODE.load(Ordering::Relaxed);
    let at = SMOKE_LOAD_MS.load(Ordering::Acquire);
    if roll == ROLL_COAL_OFF || at == 0 || sys::now_ms().saturating_sub(at) > SMOKE_LOAD_FRESH_MS {
        return;
    }
    let f = |a: &AtomicU32| {
        let v = f32::from_bits(a.load(Ordering::Relaxed));
        if v.is_finite() { v } else { 0.0 }
    };
    let load = f(&SMOKE_LOAD_BITS);
    let smoke_now = roll_coal_smoke(TARGET_CTRL_PTR.load(Ordering::Acquire), f(&SMOKE_DBG_FX_REAL_BITS));
    if load < 0.05 && smoke_now.unwrap_or(0.0) <= 0.0 {
        return;
    }
    let last = SMOKE_LOG_LAST_MS.load(Ordering::Relaxed);
    if last != 0 && now.saturating_sub(last) < SMOKE_LOG_PERIOD_MS {
        return;
    }
    SMOKE_LOG_LAST_MS.store(now, Ordering::Relaxed);
    let mode = match HOOK_MODE.load(Ordering::Acquire) {
        HOOK_MODE_DISENGAGED => "free-rev",
        HOOK_MODE_LOCKED_GEAR => "gear",
        HOOK_MODE_AUTO_RANGE => "auto",
        _ => "off",
    };
    let (speed, _) = read_live_veh_motion();
    viper::log!(
        "manual-transmission: smoke load={:.2} smoke={} throttle={:.2} fx_throttle_real={:.2} rpm={:.2} gear={} accel_demand={:.2} grade={:.2} accel={:.2} speed={:.1} clutch={:.2} state={} fx_reads={} fx_slip={} roll_coal={} intensity={}%",
        load,
        match smoke_now {
            Some(v) => format!("{v:.2}"),
            None => String::from("game"),
        },
        f(&SMOKE_DBG_THROTTLE_BITS),
        f(&SMOKE_DBG_FX_REAL_BITS),
        f(&SMOKE_DBG_RPM_BITS),
        SMOKE_DBG_GEAR.load(Ordering::Relaxed),
        f(&SMOKE_ACCEL_BITS) + f(&SMOKE_DBG_GRADE_BITS),
        f(&SMOKE_DBG_GRADE_BITS),
        f(&SMOKE_ACCEL_BITS),
        speed,
        f(&SMOKE_DBG_CLUTCH_BITS),
        mode,
        SMOKE_LOG_READS.swap(0, Ordering::Relaxed),
        SMOKE_LOG_SLIP.swap(0, Ordering::Relaxed),
        roll_coal_label(roll),
        SMOKE_INTENSITY_PCT.load(Ordering::Relaxed)
    );
}

fn controller_upkeep(g: &Game<'_>, now: u64) {
    let seq = HOOK_CLUTCH_TRACE_SEQ.load(Ordering::Acquire);
    if seq != HOOK_CLUTCH_TRACE_LOGGED.swap(seq, Ordering::AcqRel) {
        let bits = HOOK_CLUTCH_TRACE_BITS.load(Ordering::Acquire);
        let src = keys::last_key_source().map(|s| s.name()).unwrap_or("none");
        viper::log!("manual-transmission: clutch press #{seq}: {} key_src={src}", clutch_trace_line(bits));
    }
    let rev_seq = HOOK_REV_TRACE_SEQ.load(Ordering::Acquire);
    if rev_seq != HOOK_REV_TRACE_LOGGED.swap(rev_seq, Ordering::AcqRel) {
        viper::log!(
            "manual-transmission: free-rev throttle #{rev_seq}: {}",
            rev_trace_line(HOOK_REV_TRACE_BITS.load(Ordering::Acquire))
        );
    }
    let rel_seq = HOOK_REV_RELEASE_SEQ.load(Ordering::Acquire);
    if rel_seq != HOOK_REV_RELEASE_LOGGED.swap(rel_seq, Ordering::AcqRel) {
        viper::log!(
            "manual-transmission: free-rev release #{rel_seq}: peak_rpm={} engine_sound_throttle={:.2} sound_hook={} smoke_throttle={:.2} smoke_reads={} smoke_slip={} smoke_hook={} roll_coal={} load={:.2}",
            HOOK_REV_RELEASE_RPM.load(Ordering::Acquire),
            HOOK_REV_RELEASE_AUDIO.load(Ordering::Acquire) as f32 / 100.0,
            AUDIO_HOOK_INSTALLED.load(Ordering::Acquire),
            HOOK_REV_RELEASE_SMOKE.load(Ordering::Acquire) as f32 / 100.0,
            HOOK_REV_RELEASE_SMOKE_READS.load(Ordering::Acquire),
            HOOK_REV_RELEASE_SLIP_READS.load(Ordering::Acquire),
            EXHAUST_FX_HOOK_INSTALLED.load(Ordering::Acquire),
            roll_coal_label(ROLL_COAL_MODE.load(Ordering::Relaxed)),
            HOOK_REV_RELEASE_LOAD.load(Ordering::Acquire) as f32 / 100.0
        );
    }
    log_smoke_load(now);
    let checked = PS_NAMES_CHECKED_MS.load(Ordering::Relaxed);
    if checked == 0 || now.saturating_sub(checked) >= PS_NAMES_CHECK_MS {
        PS_NAMES_CHECKED_MS.store(now.max(1), Ordering::Relaxed);
        let ps = g.mods().iter().any(|(name, _, running)| *running && PS_CONTROLLER_MODS.contains(&name.as_str()));
        PS_NAMES.store(ps, Ordering::Relaxed);
    }
}

/// v0.4.15: applies the queued range / splitter presses. A range change needs the clutch in (or
/// Neutral, the automatic clutch, or "Range Shift Without Clutch"); a refused one flashes GRIND.
/// The splitter always shifts. In gear, either gets the short shift throttle cut of an upshift.
fn apply_range_split_presses(
    st: &mut State,
    now: u64,
    clutch_held: bool,
    clutch_mode: ClutchMode,
    auto_mode: bool,
) {
    let presses_range = range::RS_PENDING_RANGE.swap(0, Ordering::AcqRel);
    let presses_split = range::RS_PENDING_SPLIT.swap(0, Ordering::AcqRel);
    let mode = st.range_mode;
    if auto_mode || mode == 0 || (presses_range == 0 && presses_split == 0) {
        return;
    }
    let mut changed = false;
    if mode & range::RS_RANGE != 0 {
        for _ in 0..presses_range.min(4) {
            if range::range_shift_allowed(
                st.range_no_clutch,
                st.gear,
                clutch_held,
                clutch_mode == ClutchMode::Manual,
            ) {
                range::RS_HIGH.fetch_xor(true, Ordering::AcqRel);
                changed = true;
            } else {
                st.grind_until = now.saturating_add(GRIND_FLASH_MS);
                break;
            }
        }
    }
    if mode & range::RS_SPLIT != 0 {
        for _ in 0..presses_split.min(4) {
            range::RS_SPLIT_HIGH.fetch_xor(true, Ordering::AcqRel);
            changed = true;
        }
    }
    if !changed {
        return;
    }
    if st.gear >= 1 && !clutch_held && should_apply_shift_cut(true, st.shift_throttle_cut) {
        st.shift_cut_until = now.saturating_add(SHIFT_CUT_MS);
        HOOK_SHIFT_CUT_UNTIL_MS.store(st.shift_cut_until, Ordering::Relaxed);
    }
    viper::log!(
        "manual-transmission: range {} split {} (gear {})",
        if range::RS_HIGH.load(Ordering::Relaxed) { "high" } else { "low" },
        if range::RS_SPLIT_HIGH.load(Ordering::Relaxed) { "high" } else { "low" },
        st.gear
    );
}

fn simulation_tick(g: &Game<'_>, state: &Rc<RefCell<State>>) -> Result<Flow> {
    let now = sys::now_ms();
    SIM_TICK_MS.store(now.max(1), Ordering::Relaxed);
    controller_upkeep(g, now);
    let mut st = state.borrow_mut();

    if !st.enabled {
        st.hide_hud(g);
        st.reset_vehicle_state();
        viper::log!("manual-transmission: drive tick stopped (Manual Transmission switched off)");
        return Ok(Flow::Stop);
    }

    let coast_dt_ms = if st.last_tick_ms == 0 {
        TICK_MS
    } else {
        now.saturating_sub(st.last_tick_ms).clamp(1, 500)
    };
    let dt_ms = coast_dt_ms.min(100);
    st.last_tick_ms = now;
    let dt = dt_ms as f32 / 1000.0;
    let coast_dt = coast_dt_ms as f32 / 1000.0;

    // Find active ground vehicle driven by player.
    let Ok(me) = g.player() else {
        st.hide_hud(g);
        st.reset_vehicle_state();
        return Ok(Flow::Continue);
    };
    if let Some(text) = st.pending_notice {
        if g.notify(text).is_ok() {
            st.pending_notice = None;
        }
    }
    st.reload_range_config(g, now);
    let Ok(Some(veh)) = me.vehicle() else {
        st.off_reason = None;
        st.hook_stale_logged = false;
        st.note_exit(now);
        st.process_pending_exit(g, now);
        st.hide_hud(g);
        st.reset_vehicle_state();
        st.prev_ctrl_up = false;
        st.prev_ctrl_down = false;
        st.ctrl_up_down_since = 0;
        st.ctrl_down_down_since = 0;
        st.kb_up_down_since = 0;
        st.kb_down_down_since = 0;
        st.prev_kb_preset_up = false;
        st.prev_kb_preset_down = false;
        return Ok(Flow::Continue);
    };
    let info = match ground_vehicle_check(g, &me, &veh, &mut st) {
        Ok(info) => {
            if st.off_reason.take().is_some() {
                viper::log!("manual-transmission: controlling the car again");
            }
            Some(info)
        }
        Err(reason) => {
            if st.off_reason != Some(reason) {
                st.off_reason = Some(reason);
                let model = veh.model().map(|m| m.hash()).unwrap_or(0);
                viper::log!("manual-transmission: left to the game: {reason} (vehicle model {model:016X})");
            }
            None
        }
    };
    let Some(info) = info else {
        // A cutscene or death is not "left running": forget the pending gear. (During the exit
        // animation the player can briefly stop being the driver; that keeps it.)
        if g.cutscene_active() || !me.death_state().is_ok_and(player_alive) {
            st.last_driven = None;
        }
        st.hide_hud(g);
        st.reset_vehicle_state();
        st.prev_ctrl_up = false;
        st.prev_ctrl_down = false;
        st.ctrl_up_down_since = 0;
        st.ctrl_down_down_since = 0;
        st.kb_up_down_since = 0;
        st.kb_down_down_since = 0;
        st.prev_kb_preset_up = false;
        st.prev_kb_preset_down = false;
        return Ok(Flow::Continue);
    };

    let veh_key = (veh.address(), veh.slot());
    // v0.4.1: effective armed state (weapon seen within `ARMED_GRACE_MS`, or drive-by aim held).
    let driver_armed = note_driver_armed(now, game_says_armed(g, &me));
    HOOK_AUTO_CLUTCH_ARMED.store(st.auto_clutch_armed, Ordering::Relaxed);
    let auto_mode = st.is_auto();
    // v0.4.6: clutch input blocked while armed (all of it with `Auto-Clutch While Armed`, else
    // only an R1/L1 clutch button, which is the drive-by fire/aim button while armed).
    let armed_block = !auto_mode && armed_clutch_block(st.auto_clutch_armed, st.ctrl_clutch, driver_armed);
    HOOK_AUTO_MODE.store(auto_mode, Ordering::Relaxed);
    // Automatic mode has no clutch pedal: behave as Auto Clutch (no stalls, no clutch input).
    let eff_clutch_mode = if auto_mode {
        ClutchMode::Auto
    } else {
        effective_clutch_mode(st.clutch_mode, st.auto_clutch_armed, driver_armed)
    };
    let eff_ctrl_clutch = if auto_mode {
        ControllerClutch::Off
    } else {
        effective_controller_clutch(st.ctrl_clutch, armed_block)
    };
    if armed_block {
        st.clutch_latch_until = 0;
        HOOK_CLUTCH_LATCH_UNTIL_MS.store(0, Ordering::Relaxed);
    }

    let vel = veh.velocity().unwrap_or(Vec3::ZERO);
    let basis = veh.basis().ok();
    let fwd = basis.map(|b| b[1]).unwrap_or(Vec3::new(0.0, 1.0, 0.0));
    let up = basis.map(|b| b[2]).unwrap_or(Vec3::new(0.0, 0.0, 1.0));
    let fwd_speed = vel.x * fwd.x + vel.y * fwd.y + vel.z * fwd.z;

    // v0.4.17: the gearbox hook must keep being called while a car the mod controls is driven.
    let hook_ago = now.saturating_sub(HOOK_CALL_MS.load(Ordering::Relaxed));
    if st.active_veh == Some(veh_key) && hook_ago > HOOK_STALE_MS {
        if !st.hook_stale_logged {
            st.hook_stale_logged = true;
            let undone = gearbox_hook_undone();
            viper::log!(
                "manual-transmission: the gearbox hook has not been called for {hook_ago} ms (call site {})",
                if undone { "holds the game's own call again: re-installing" } else { "still patched" }
            );
            if undone {
                HOOK_INSTALLED.store(false, Ordering::Release);
                if let Err(e) = install_gearbox_hook() {
                    viper::log!("manual-transmission: re-installing the gearbox hook failed: {e}");
                }
            }
        }
    } else if hook_ago <= HOOK_STALE_MS {
        st.hook_stale_logged = false;
    }

    // Detect vehicle change (player entered a new car/bike/truck).
    if st.active_veh != Some(veh_key) || st.active_trans != info.ptr {
        st.release_active_transmission();
        st.active_veh = Some(veh_key);
        st.active_trans = info.ptr;
        st.top_gear = info.top_gear;
        st.rev_idx = info.rev_idx;
        st.first_fwd_idx = info.first_fwd_idx;
        st.stalled = false;
        st.stall_accum_ms = 0;

        // Starting gear (v0.4.0): a car left running remembers its gear; a car already rolling
        // matches its real gear; anything else (unstarted cars, after loads and cutscenes) starts
        // in Neutral / Park so it never creeps off on its own.
        let model = veh.model().map(|m| m.hash()).unwrap_or(0);
        st.active_model = model;
        // v0.4.20: resolve the vehicle's factory default range/splitter fit, license plate, and
        // any purchased per-car gearbox upgrade.
        st.active_plate = read_vehicle_plate(veh.address());
        st.active_car_key = range::car_store_key(model, st.active_plate.as_deref());
        let veh_type = read_model_veh_type_label(model);
        st.active_default_fit = range::default_fit(model, veh_type);
        st.active_default_jake = range::default_jake_fit(model);
        range::reset_box();
        st.refresh_active_range_mode();
        st.refresh_active_jake_mode();
        viper::log!(
            "manual-transmission: vehicle {} ({model:#018x}) type={veh_type:#010x} plate={} default={} installed={} policy={} -> {} | jake_default={} jake_installed={} jake_policy={} -> {}",
            st.active_car_label(),
            st.active_plate.as_deref().unwrap_or("<none>"),
            range::fit_short_label(st.active_default_fit),
            st.active_installed_fit().map_or("none", range::fit_short_label),
            range::policy_label(st.range_policy),
            range::mode_label(st.range_mode),
            st.active_default_jake,
            st.active_installed_jake().unwrap_or(false),
            range::jake_policy_label(st.jake_policy),
            st.jake_brake.label()
        );
        let mut remembered = st.remembered.remove(&veh_key);
        if let Some((k, r)) = st.pending_exit {
            if k == veh_key {
                st.pending_exit = None;
                remembered = Some(r);
            }
        }
        let real_logical = (info.current_gear >= info.first_fwd_idx).then(|| {
            (info.current_gear - info.first_fwd_idx + 1).clamp(1, info.top_gear as i32) as i8
        });
        let (gear, sel) = resolve_start_gear(
            remembered,
            model,
            veh.is_engine_on().unwrap_or(false),
            fwd_speed,
            real_logical,
            info.current_gear == info.rev_idx,
            st.start_gear,
            st.is_auto(),
        );
        st.gear = gear.clamp(-1, st.top_gear);
        st.auto_sel = sel;

        let hold_gear = (info.num_gears - 1).max(info.first_fwd_idx);
        HOOK_NEUTRAL_HOLD_GEAR.store(hold_gear, Ordering::Relaxed);
        HOOK_TOP_GEAR.store(st.top_gear as i32, Ordering::Relaxed);
        HOOK_REV_IDX.store(st.rev_idx, Ordering::Relaxed);
        HOOK_FIRST_FWD_IDX.store(st.first_fwd_idx, Ordering::Relaxed);
        HOOK_LOGICAL_GEAR.store(st.gear as i32, Ordering::Relaxed);
        HOOK_CTRL_PRESET.store(st.ctrl_preset as u8, Ordering::Relaxed);
        HOOK_CTRL_CLUTCH.store(st.ctrl_clutch as u8, Ordering::Relaxed);
        HOOK_MANUAL_CLUTCH.store(st.clutch_mode == ClutchMode::Manual, Ordering::Relaxed);
        HOOK_SHIFT_THROTTLE_CUT.store(st.shift_throttle_cut, Ordering::Relaxed);
        HOOK_CLUTCH_CREEP_MODE.store(st.clutch_creep as u8, Ordering::Relaxed);
        HOOK_LAUNCH_BITE_MODE.store(st.launch_bite as u8, Ordering::Relaxed);
        TARGET_VEH_SLOT.store(veh.slot(), Ordering::Relaxed);
        TARGET_VEH_PTR.store(veh.address(), Ordering::Release);
        TARGET_TRANS_PTR.store(info.ptr, Ordering::Release);
        if let Some(ctrl) = get_vehicle_control(veh.address()) {
            TARGET_CTRL_PTR.store(ctrl, Ordering::Release);
        }
    } else {
        st.top_gear = info.top_gear;
        st.rev_idx = info.rev_idx;
        st.first_fwd_idx = info.first_fwd_idx;
        HOOK_TOP_GEAR.store(st.top_gear as i32, Ordering::Relaxed);
        HOOK_REV_IDX.store(st.rev_idx, Ordering::Relaxed);
        HOOK_FIRST_FWD_IDX.store(st.first_fwd_idx, Ordering::Relaxed);
        HOOK_CTRL_PRESET.store(st.ctrl_preset as u8, Ordering::Relaxed);
        HOOK_CTRL_CLUTCH.store(st.ctrl_clutch as u8, Ordering::Relaxed);
        HOOK_MANUAL_CLUTCH.store(st.clutch_mode == ClutchMode::Manual, Ordering::Relaxed);
        HOOK_SHIFT_THROTTLE_CUT.store(st.shift_throttle_cut, Ordering::Relaxed);
        HOOK_CLUTCH_CREEP_MODE.store(st.clutch_creep as u8, Ordering::Relaxed);
        HOOK_LAUNCH_BITE_MODE.store(st.launch_bite as u8, Ordering::Relaxed);
        TARGET_VEH_SLOT.store(veh.slot(), Ordering::Relaxed);
        TARGET_VEH_PTR.store(veh.address(), Ordering::Release);
        if TARGET_CTRL_PTR.load(Ordering::Relaxed) == 0 {
            if let Some(ctrl) = get_vehicle_control(veh.address()) {
                TARGET_CTRL_PTR.store(ctrl, Ordering::Release);
            }
        }
        // If the vehicle's license plate streamed in after we entered it, update the car key and
        // re-check any persisted per-car upgrade once.
        if st.active_plate.is_none() && st.active_model != 0 {
            if let Some(plate) = read_vehicle_plate(veh.address()) {
                st.active_plate = Some(plate);
                st.active_car_key = range::car_store_key(st.active_model, st.active_plate.as_deref());
                st.refresh_active_range_mode();
                st.refresh_active_jake_mode();
                viper::log!(
                    "manual-transmission: vehicle plate resolved for {} (installed={} -> {}, jake_installed={} -> {})",
                    st.active_car_label(),
                    st.active_installed_fit().map_or("none", range::fit_short_label),
                    range::mode_label(st.range_mode),
                    st.active_installed_jake().unwrap_or(false),
                    st.jake_brake.label()
                );
            }
        }
    }
    HOOK_FWD_SPEED_BITS.store(fwd_speed.to_bits(), Ordering::Relaxed);
    HOOK_FWD_Z_BITS.store(fwd.z.to_bits(), Ordering::Relaxed);

    // Handle optional controller shift preset (edge-detected) AND Shift+rebound-key bypass
    // (VIper's `Hotkeys` requires exact modifier match, so holding Left Shift for clutch
    // would otherwise swallow user-rebound `shift_up`/`shift_down`/`neutral` keys that don't
    // already have a `Shift+<key>` chord).
    // v0.4.20: block ALL keyboard driving/shifting/clutch reads while any VIper mod menu is open.
    let menu_blocking = bus::any_menu_blocking(now);
    let action_shifted = st.action_shifted_this_tick;
    st.action_shifted_this_tick = false;

    let kb = if menu_blocking {
        keys::KeyTable([0u8; 256])
    } else {
        read_game_keyboard()
    };
    let shift_down = !menu_blocking && State::is_shift_down(&kb);
    let bypass_up_now = !menu_blocking && st.shift_up_bypass_keys.iter().any(|&k| kb.is_down(k));
    let bypass_down_now = !menu_blocking && st.shift_down_bypass_keys.iter().any(|&k| kb.is_down(k));
    let bypass_neutral_now = !menu_blocking && st.neutral_bypass_keys.iter().any(|&k| kb.is_down(k));

    let bypass_up_edge = !menu_blocking
        && should_trigger_shift_bypass(
            shift_down,
            bypass_up_now,
            st.prev_bypass_up,
            action_shifted,
            now,
            st.last_shift_ms,
        );
    let bypass_down_edge = !menu_blocking
        && should_trigger_shift_bypass(
            shift_down,
            bypass_down_now,
            st.prev_bypass_down,
            action_shifted,
            now,
            st.last_shift_ms,
        );
    let bypass_neutral_edge = !menu_blocking
        && should_trigger_shift_bypass(
            shift_down,
            bypass_neutral_now,
            st.prev_bypass_neutral,
            action_shifted,
            now,
            st.last_shift_ms,
        );
    st.prev_bypass_up = bypass_up_now;
    st.prev_bypass_down = bypass_down_now;
    st.prev_bypass_neutral = bypass_neutral_now;

    // Optional in-game Keyboard Preset (`E/Q`, `R/F`, `Num+/Num-`) works with or without Shift held.
    let (kb_preset_up_now, kb_preset_down_now) = if menu_blocking {
        (false, false)
    } else {
        match st.kb_preset.shift_keys() {
            Some((up_k, down_k)) => (kb.is_down(up_k), kb.is_down(down_k)),
            None => (false, false),
        }
    };
    let preset_can_shift = !menu_blocking && !action_shifted && can_shift_now(now, st.last_shift_ms);
    let kb_preset_up_edge = preset_can_shift && kb_preset_up_now && !st.prev_kb_preset_up;
    let kb_preset_down_edge = preset_can_shift && kb_preset_down_now && !st.prev_kb_preset_down;
    st.prev_kb_preset_up = kb_preset_up_now;
    st.prev_kb_preset_down = kb_preset_down_now;

    // Read live hardware gamepad state once per tick via `viper::pad::read_game_pad` (covers
    // BOTH XInput Xbox controllers AND native DualSense/HID controllers via VIper's shared bus,
    // completely immune to `DISABLE_CONTROL_ACTION` so shifting fires on frame 0 with 0 ms delay!).
    let pad_state = pad::read_game_pad(now);
    let pad_lt = pad_state.left_trigger as f32 / 255.0;
    let pad_rt = pad_state.right_trigger as f32 / 255.0;

    // When our 60 Hz `CTransmission::Update` hook is active, `poll_controls_from_physics` handles
    // controller shift edge-detection, clutch hold, and conflict suppression at 60 Hz (with
    // `also_related = false` so `INPUT_FRONTEND_*` never blinds DualSense!). Drain any queued
    // shifts here without double-polling. Only fall back to home-thread polling if the hook is off.
    let physics_ctrl_active = HOOK_INSTALLED.load(Ordering::Acquire);
    let pending_ctrl_delta = if physics_ctrl_active {
        HOOK_PENDING_SHIFT_DELTA.swap(0, Ordering::AcqRel)
    } else {
        0
    };
    let eff_ctrl_preset = effective_controller_preset(st.ctrl_preset, armed_block);
    let (ctrl_up_edge, ctrl_down_edge) = if physics_ctrl_active {
        (false, false)
    } else {
        let (game_ctrl_up, game_ctrl_down) = match eff_ctrl_preset {
            ControllerPreset::Off => (false, false),
            ControllerPreset::CircleSquare => (
                ctrl_active(g, CTRL_FRONTEND_CANCEL),
                ctrl_active(g, CTRL_FRONTEND_X),
            ),
            ControllerPreset::LbRb => (
                ctrl_active(g, CTRL_FRONTEND_RB),
                ctrl_active(g, CTRL_FRONTEND_LB),
            ),
            ControllerPreset::DpadUpDown => (
                ctrl_active(g, CTRL_FRONTEND_UP),
                ctrl_active(g, CTRL_FRONTEND_DOWN),
            ),
        };
        let (ctrl_up_now, ctrl_down_now) = resolve_controller_shift_inputs(
            eff_ctrl_preset,
            pad_state.buttons,
            game_ctrl_up,
            game_ctrl_down,
        );
        let last_shift_ms = st.last_shift_ms;
        let st_ref = &mut *st;
        let (up_e, suppress_up) = step_controller_shift_button(
            ctrl_up_now,
            &mut st_ref.prev_ctrl_up,
            &mut st_ref.ctrl_up_down_since,
            now,
            action_shifted,
            last_shift_ms,
        );
        let (down_e, suppress_down) = step_controller_shift_button(
            ctrl_down_now,
            &mut st_ref.prev_ctrl_down,
            &mut st_ref.ctrl_down_down_since,
            now,
            action_shifted,
            last_shift_ms,
        );
        let ctx = SuppressCtx {
            armed: armed_block,
            dpad_lr_held: (pad_state.buttons & (XINPUT_DPAD_LEFT | XINPUT_DPAD_RIGHT)) != 0,
        };
        suppress_controller_conflicts_raw(eff_ctrl_preset, suppress_up, suppress_down, eff_ctrl_clutch, ctx);
        (up_e, down_e)
    };
    let ext_pedal = if menu_blocking || auto_mode {
        0.0
    } else {
        ext_clutch_pedal_now(now)
    };
    let ext_clutch_disengaged = ext_pedal >= EXT_CLUTCH_DISENGAGE_THRESHOLD;
    let clutch_held = if menu_blocking || auto_mode {
        false
    } else if ext_clutch_disengaged {
        true
    } else if armed_block || HOOK_CLUTCH_PRESS_IGNORED.load(Ordering::Acquire) {
        false
    } else {
        st.is_clutch_held(g, now, pad_state.buttons)
    };
    let clutch_for_shift = clutch_held || (!menu_blocking && !auto_mode && ext_pedal >= EXT_CLUTCH_SHIFT_THRESHOLD);

    let kb_up_any_down =
        kb_preset_up_now || st.shift_up_keys.iter().any(|&k| kb.is_down(k));
    let kb_down_any_down =
        kb_preset_down_now || st.shift_down_keys.iter().any(|&k| kb.is_down(k));
    if kb_up_any_down {
        if st.kb_up_down_since == 0 {
            st.kb_up_down_since = now;
        }
    } else {
        st.kb_up_down_since = 0;
    }
    if kb_down_any_down {
        if st.kb_down_down_since == 0 {
            st.kb_down_down_since = now;
        }
    } else {
        st.kb_down_down_since = 0;
    }

    // Continuously suppress in-car melee & key-specific conflicts when keyboard shift keys
    // (either from a Keyboard Preset or custom `[keys]` bindings) overlap gameplay controls,
    // releasing cleanly once held continuously for >= 300 ms!
    let preset_pair = st.kb_preset.shift_keys();
    let kb_up_has_conflict = st
        .shift_up_keys
        .iter()
        .copied()
        .chain(preset_pair.map(|(u, _)| u))
        .any(key_conflicts_with_in_car_melee);
    let kb_down_has_conflict = st
        .shift_down_keys
        .iter()
        .copied()
        .chain(preset_pair.map(|(_, d)| d))
        .any(key_conflicts_with_in_car_melee);

    let suppress_kb_up = kb_up_has_conflict
        && should_suppress_hold_conflict(kb_up_any_down, st.kb_up_down_since, now);
    let suppress_kb_down = kb_down_has_conflict
        && should_suppress_hold_conflict(kb_down_any_down, st.kb_down_down_since, now);
    if suppress_kb_up || suppress_kb_down {
        disable_in_car_melee(g, armed_block);
    }
    if suppress_kb_up {
        for &k in &st.shift_up_keys {
            disable_key_specific_conflicts(g, k, armed_block);
        }
        if let Some((u, _)) = preset_pair {
            disable_key_specific_conflicts(g, u, armed_block);
        }
    }
    if suppress_kb_down {
        for &k in &st.shift_down_keys {
            disable_key_specific_conflicts(g, k, armed_block);
        }
        if let Some((_, d)) = preset_pair {
            disable_key_specific_conflicts(g, d, armed_block);
        }
    }

    let shift_up_edge = ctrl_up_edge || kb_preset_up_edge || bypass_up_edge;
    let shift_down_edge = ctrl_down_edge || kb_preset_down_edge || bypass_down_edge;

    if auto_mode {
        // Automatic selector, gate order P R N D 2 1, one notch per press (P only below walking pace).
        let mut total_delta = pending_ctrl_delta;
        if shift_up_edge {
            total_delta += 1;
        } else if shift_down_edge {
            total_delta -= 1;
        }
        if bypass_neutral_edge {
            st.auto_sel = AutoSel::N;
            st.last_shift_ms = now;
        } else if total_delta != 0 {
            let step = total_delta.signum() as i8;
            for _ in 0..total_delta.unsigned_abs().min(6) {
                st.auto_sel = st.auto_sel.step(step, fwd_speed.abs());
            }
            st.last_shift_ms = now;
        }
        st.gear = auto_sel_gear(st.auto_sel, &info);
        st.stall_accum_ms = 0;
    } else if bypass_neutral_edge {
        st.gear = 0;
        st.last_shift_ms = now;
        st.stall_accum_ms = 0;
    } else {
        let mut total_delta = pending_ctrl_delta;
        if shift_up_edge {
            total_delta += 1;
        } else if shift_down_edge {
            total_delta -= 1;
        }
        if total_delta != 0 {
            let step = total_delta.signum() as i8;
            let count = total_delta.unsigned_abs().min(8);
            for _ in 0..count {
                let target = (st.gear + step).clamp(-1, st.top_gear);
                if target == st.gear {
                    break;
                }
                if eff_clutch_mode == ClutchMode::Manual && target != 0 && !clutch_for_shift {
                    st.grind_until = now.saturating_add(GRIND_FLASH_MS);
                    break;
                }
                let was_upshift = st.gear >= 1 && target > st.gear;
                let was_downshift = target >= 1 && target < st.gear;
                st.gear = target;
                st.last_shift_ms = now;
                st.stall_accum_ms = 0;
                if should_apply_shift_cut(was_upshift, st.shift_throttle_cut) {
                    st.shift_cut_until = now.saturating_add(SHIFT_CUT_MS);
                    HOOK_SHIFT_CUT_UNTIL_MS.store(st.shift_cut_until, Ordering::Relaxed);
                }
                if was_downshift {
                    st.downshift_surge_until = now.saturating_add(DOWNSHIFT_SURGE_MS);
                }
            }
        }
    }
    // v0.4.15: range box / splitter presses (polled at 60 Hz by the physics hook, here otherwise).
    if menu_blocking {
        range::RS_PENDING_RANGE.store(0, Ordering::Relaxed);
        range::RS_PENDING_SPLIT.store(0, Ordering::Relaxed);
        range::RS_PENDING_CYCLE.store(0, Ordering::Relaxed);
    } else {
        if !physics_ctrl_active {
            poll_range_split_raw(now, auto_mode, st.ctrl_preset, pad_state.buttons);
        }
        apply_range_split_presses(&mut st, now, clutch_for_shift, eff_clutch_mode, auto_mode);
        // v0.4.20: mode-cycle pad presses cycle `range_policy` (Auto / Off / Range / Splitter / Both).
        let cycles = range::RS_PENDING_CYCLE.swap(0, Ordering::AcqRel);
        if cycles > 0 && st.enabled {
            for _ in 0..cycles.min(4) {
                st.range_policy = range::next_policy(st.range_policy);
            }
            st.refresh_active_range_mode();
            st.save(g);
            let policy_lbl = range::policy_label(st.range_policy);
            let eff_lbl = range::mode_label(st.range_mode);
            viper::log!("manual-transmission: range / splitter policy -> {policy_lbl} (effective {eff_lbl}, pad)");
            let _ = g.notify(&format!("Manual Transmission: Range / Splitter: {policy_lbl}"));
        }
    }
    HOOK_LOGICAL_GEAR.store(st.gear as i32, Ordering::Relaxed);
    HOOK_AUTO_SEL.store(st.auto_sel as u8, Ordering::Relaxed);
    // v0.4.1: `1` is a range too (min = max = 1st), enforced by the same gearbox clamp as `2` / `D`.
    let auto_range = auto_mode && matches!(st.auto_sel, AutoSel::L1 | AutoSel::L2 | AutoSel::D);
    if !st.stalled {
        let sel = if auto_mode {
            st.auto_sel
        } else {
            match st.gear {
                g if g < 0 => AutoSel::R,
                0 => AutoSel::N,
                _ => AutoSel::D,
            }
        };
        st.last_driven = Some((
            veh_key,
            RememberedGear {
                gear: st.gear,
                sel,
                model: st.active_model,
                at_ms: now,
            },
        ));
    }

    // Read live engine RPM directly from `CEngine`.
    let live_sample = read_live_engine_rpm(veh.address());
    if let Some(sample) = live_sample {
        HOOK_CENGINE_PTR.store(sample.c_eng, Ordering::Release);
        st.rpm = sample.rpm;
        st.idle_rpm = sample.idle_rpm;
        st.redline_rpm = sample.redline_rpm;
        st.rpm_ratio = sample.ratio;
    }

    // Read raw driver inputs (BEFORE disabling `INPUT_VEH_ACCELERATE` or overriding channels).
    // Include `INPUT_FRONTEND_RT` / `INPUT_FRONTEND_LT` (never disabled because all disables use
    // `also_related = false`) alongside `W` and hardware `RT`/`LT` so DualSense free-revving &
    // stall restart work smoothly even while `INPUT_VEH_ACCELERATE` is continuously disabled!
    let ctrl_throttle_in = if menu_blocking {
        0.0
    } else {
        game_throttle_value(|c| controls::value(g, c).max(controls::raw_value(g, c)))
    };
    let throttle_in = if menu_blocking {
        0.0
    } else {
        resolve_free_rev_throttle(ctrl_throttle_in, kb.is_down(Key::W), pad_rt)
    };
    let brake_in = if menu_blocking {
        0.0
    } else {
        controls::value(g, CTRL_VEH_BRAKE)
            .max(controls::value(g, CTRL_FRONTEND_LT))
            .clamp(0.0, 1.0)
            .max(pad_lt)
    };
    let handbrake = !menu_blocking && controls::pressed(g, CTRL_VEH_HANDBRAKE);

    // Handle stalled engine restart.
    if st.stalled {
        HOOK_STALLED.store(true, Ordering::Release);
        HOOK_ENGINE_OFF.store(false, Ordering::Relaxed);
        HOOK_FREE_REV_ACTIVE.store(false, Ordering::Release);
        HOOK_FREE_REV_THROTTLE_BITS.store(0, Ordering::Relaxed);
        HOOK_FREE_REV_OMEGA_BITS.store(0, Ordering::Relaxed);
        HOOK_MODE.store(HOOK_MODE_DISENGAGED, Ordering::Release);
        publish_ctrl_override(CTRL_OVERRIDE_THROTTLE_ONLY, 0.0, brake_in);
        set_vehicle_channels(veh.address(), Some(0.0), None, CHANNEL_OVERRIDE_TTL_MS);
        if throttle_in > 0.25 && (st.gear == 0 || clutch_held || eff_clutch_mode == ClutchMode::Auto) {
            let _ = veh.set_engine_on(true, true, false);
            st.stalled = false;
            st.stall_accum_ms = 0;
            HOOK_STALLED.store(false, Ordering::Release);
        }
        st.update_hud(g, now, fwd_speed, HUD_STATUS_STALL);
        return Ok(Flow::Continue);
    }
    HOOK_STALLED.store(false, Ordering::Relaxed);

    // Check if engine is externally turned off.
    let engine_on = veh.is_engine_on().unwrap_or(true);
    if !engine_on {
        HOOK_ENGINE_OFF.store(true, Ordering::Release);
        HOOK_FREE_REV_ACTIVE.store(false, Ordering::Release);
        HOOK_FREE_REV_THROTTLE_BITS.store(0, Ordering::Relaxed);
        HOOK_FREE_REV_OMEGA_BITS.store(0, Ordering::Relaxed);
        HOOK_MODE.store(HOOK_MODE_DISENGAGED, Ordering::Release);
        publish_ctrl_override(CTRL_OVERRIDE_OFF, 0.0, 0.0);
        st.update_hud(g, now, fwd_speed, HUD_STATUS_MT);
        return Ok(Flow::Continue);
    }
    HOOK_ENGINE_OFF.store(false, Ordering::Relaxed);

    // Manual clutch stall check: releasing clutch in gear at near-zero speed with no throttle.
    // Feathering an analog wheel clutch pedal past `EXT_CLUTCH_STALL_RELIEF` (35%) prevents stalls.
    if eff_clutch_mode == ClutchMode::Manual
        && st.stall_engine
        && st.gear != 0
        && !clutch_held
        && ext_pedal < EXT_CLUTCH_STALL_RELIEF
        && fwd_speed.abs() < 1.35
        && throttle_in < 0.12
    {
        st.stall_accum_ms = st.stall_accum_ms.saturating_add(dt_ms);
        if st.stall_accum_ms >= STALL_HOLD_MS {
            st.stalled = true;
            HOOK_STALLED.store(true, Ordering::Release);
            HOOK_FREE_REV_ACTIVE.store(false, Ordering::Release);
            HOOK_FREE_REV_THROTTLE_BITS.store(0, Ordering::Relaxed);
            HOOK_FREE_REV_OMEGA_BITS.store(0, Ordering::Relaxed);
            HOOK_MODE.store(HOOK_MODE_DISENGAGED, Ordering::Release);
            publish_ctrl_override(CTRL_OVERRIDE_THROTTLE_ONLY, 0.0, brake_in);
            let _ = veh.set_engine_on(false, true, true);
            set_vehicle_channels(veh.address(), Some(0.0), None, CHANNEL_OVERRIDE_TTL_MS);
            st.update_hud(g, now, fwd_speed, HUD_STATUS_STALL);
            return Ok(Flow::Continue);
        }
    } else {
        st.stall_accum_ms = 0;
    }

    let in_shift_cut = is_shift_cut_active(now, st.shift_cut_until, st.shift_throttle_cut);
    let decoupled = should_disengage_drivetrain(st.gear, clutch_held, in_shift_cut);

    // Ground/airborne check (only needed when coupled in gear for Engine Braking, Clutch Creep,
    // and Launch Bite).
    let airborne = if decoupled {
        false
    } else {
        let pos = veh.position().ok();
        let gz = pos.and_then(|p| engine::ground_z(Vec3::new(p.x, p.y, p.z + 1.0)));
        is_vehicle_airborne(
            up.z,
            pos.map(|p| p.z).unwrap_or(0.0),
            gz,
            vel.z,
            fwd.z,
            fwd_speed,
        )
    };
    HOOK_AIRBORNE.store(airborne, Ordering::Relaxed);

    // Coordinate Launch Bite state across clutch-drop, N -> 1st/R rev-launch, and burnout release.
    if decoupled {
        st.was_decoupled = true;
        st.burnout_active = false;
        st.burnout_rev_ratio = 0.0;
        st.launch_bite_state.cancel();
        HOOK_LAUNCH_UNTIL_MS.store(0, Ordering::Release);
        HOOK_LAUNCH_DIR.store(0, Ordering::Relaxed);
    } else {
        let hook_until = HOOK_LAUNCH_UNTIL_MS.load(Ordering::Acquire);
        if hook_until > now && st.launch_bite_state.until_ms != hook_until {
            let dir = HOOK_LAUNCH_DIR.load(Ordering::Relaxed) as i8;
            let rev = f32::from_bits(HOOK_LAUNCH_REV_RATIO_BITS.load(Ordering::Relaxed));
            st.launch_bite_state.start_ms = HOOK_LAUNCH_START_MS.load(Ordering::Relaxed);
            st.launch_bite_state.until_ms = hook_until;
            st.launch_bite_state.rev_ratio = rev.clamp(0.0, 1.0);
            st.launch_bite_state.dir = dir;
        } else if st.was_decoupled
            && !airborne
            && !auto_range
            && st.launch_bite != LaunchBiteMode::Off
            && (st.gear == 1 || st.gear == -1)
            && brake_in < 0.08
            && !handbrake
            && throttle_in >= 0.10
        {
            let last_rev_ms = HOOK_LAST_REV_MS.load(Ordering::Relaxed);
            let last_rev = f32::from_bits(HOOK_LAST_REV_RATIO_BITS.load(Ordering::Relaxed));
            if last_rev.is_finite()
                && last_rev >= LAUNCH_REV_THRESHOLD
                && last_rev_ms > 0
                && now.saturating_sub(last_rev_ms) <= LAUNCH_REV_FRESH_MS
            {
                let dir: i8 = if st.gear < 0 { -1 } else { 1 };
                let launch_mode = st.launch_bite;
                st.launch_bite_state.arm(now, launch_mode, last_rev, dir);
                publish_launch_bite_atomics(now, launch_mode.duration_ms(), last_rev, dir as i32);
            }
        }
        st.was_decoupled = false;

        // Track stationary/low-speed burnouts in 1st or Reverse and arm Launch Bite on brake release.
        let in_burnout = !airborne
            && (st.gear == 1 || st.gear == -1)
            && throttle_in > 0.1
            && brake_in > 0.1
            && fwd_speed.abs() < 3.0;
        if in_burnout {
            st.burnout_active = true;
            let rpm_norm = ((st.rpm - st.idle_rpm) / (st.redline_rpm - st.idle_rpm).max(1.0))
                .clamp(0.0, 1.0);
            let target_rev = rpm_norm.max(throttle_in * 0.80).clamp(0.0, 1.0);
            let blend = (dt * 4.0).min(1.0);
            st.burnout_rev_ratio = (st.burnout_rev_ratio
                + (target_rev - st.burnout_rev_ratio).max(0.0) * blend)
                .max(rpm_norm);
        } else if st.burnout_active {
            st.burnout_active = false;
            if !airborne
                && !auto_range
                && (st.gear == 1 || st.gear == -1)
                && brake_in < 0.08
                && throttle_in > 0.15
                && !handbrake
                && st.launch_bite != LaunchBiteMode::Off
                && st.burnout_rev_ratio >= LAUNCH_REV_THRESHOLD
            {
                let dir: i8 = if st.gear < 0 { -1 } else { 1 };
                let launch_mode = st.launch_bite;
                let rev = st.burnout_rev_ratio;
                st.launch_bite_state.arm(now, launch_mode, rev, dir);
                publish_launch_bite_atomics(
                    now,
                    launch_mode.duration_ms(),
                    rev,
                    dir as i32,
                );
            }
            st.burnout_rev_ratio = 0.0;
        }
    }

    // -----------------------------------------------------------------------
    // Real GTA VI `CTransmission` + `VehicleControlComponent` coordination
    // -----------------------------------------------------------------------
    if decoupled {
        // Neutral / Clutch held / Shift cut:
        // 1. Disable `INPUT_VEH_ACCELERATE` on every tick so GTA VI's native `CVehicle::ProcessControl`
        //    cannot read `W`/`RT` directly and suppress coasting drag or apply residual forward drive!
        // 2. Force `KEY_THROTTLE = 0.0` in BOTH `VehicleControl_SetChannel` and `CTransmission::Update`.
        // 3. Publish raw `throttle_in` (still readable via `W` / XInput `RT`) to
        //    `HOOK_FREE_REV_THROTTLE_BITS` so `CEngine::omega` free-revs cleanly.
        // 4. Enforce a natural flat-ground rolling-resistance coast-down floor if GTA VI's post-update
        //    viscous coupling still tries to maintain speed while free-revving in motion.
        controls::disable(g, CTRL_VEH_ACCELERATE);

        let (cmd_throttle, cmd_brake) = compute_neutral_channels(
            throttle_in,
            brake_in,
            in_shift_cut,
            st.gear,
            clutch_held,
        );
        // Automatic `P`: hold the car on the service brake (parking pawl).
        let cmd_brake = if auto_mode && st.auto_sel == AutoSel::P {
            Some(1.0)
        } else {
            cmd_brake
        };
        let t_val = cmd_throttle.unwrap_or(0.0);
        let b_val = cmd_brake.unwrap_or(brake_in);
        let free_rev_active = !(in_shift_cut && st.gear != 0 && !clutch_held);
        let free_rev_t = if free_rev_active && throttle_in > 0.02 {
            throttle_in
        } else {
            0.0
        };
        if !free_rev_active {
            HOOK_FREE_REV_OMEGA_BITS.store(0, Ordering::Relaxed);
        }
        HOOK_FREE_REV_THROTTLE_BITS.store(free_rev_t.to_bits(), Ordering::Relaxed);
        HOOK_REV_LIMITER_ENABLED.store(st.rev_limiter, Ordering::Relaxed);
        HOOK_FREE_REV_ACTIVE.store(free_rev_active, Ordering::Release);
        HOOK_MODE.store(HOOK_MODE_DISENGAGED, Ordering::Release);
        publish_ctrl_override(
            if cmd_brake.is_some() {
                CTRL_OVERRIDE_FORCE
            } else {
                CTRL_OVERRIDE_THROTTLE_ONLY
            },
            t_val,
            b_val,
        );
        set_vehicle_channels(veh.address(), cmd_throttle, cmd_brake, DISENGAGED_CHANNEL_TTL_MS);
        st.was_channel_overridden = true;

        if st.gear == 0 || clutch_held {
            let coast_decel = compute_disengaged_coast_decel(
                fwd_speed,
                fwd.z,
                brake_in,
                handbrake,
                st.prev_decoupled_speed,
                coast_dt,
            );
            if coast_decel > 0.0005 {
                let sign = if fwd_speed >= 0.0 { 1.0 } else { -1.0 };
                let damped = Vec3::new(
                    vel.x - fwd.x * sign * coast_decel,
                    vel.y - fwd.y * sign * coast_decel,
                    vel.z - fwd.z * sign * coast_decel,
                );
                let _ = veh.set_velocity(damped);
                st.prev_decoupled_speed = Some(fwd_speed - sign * coast_decel);
            } else {
                st.prev_decoupled_speed = Some(fwd_speed);
            }
        } else {
            st.prev_decoupled_speed = None;
        }
    } else if st.gear < 0 {
        st.prev_decoupled_speed = None;
        // Reverse gear (`R`):
        // Physics hook locks `CTransmission` to `reverse_gear_index` (`ratios[rev] < 0`).
        // Synchronous `VehicleControl_SetChannel` detour + direct channel write force
        // `KEY_THROTTLE = -t_in` and `KEY_BRAKE = 0.0` on EVERY frame so GTA VI's arcade
        // "W while reversing = hit brakes" can NEVER fight reverse!
        HOOK_FREE_REV_ACTIVE.store(false, Ordering::Release);
        HOOK_FREE_REV_THROTTLE_BITS.store(0, Ordering::Relaxed);
        HOOK_FREE_REV_OMEGA_BITS.store(0, Ordering::Relaxed);
        HOOK_TARGET_GEAR.store(st.rev_idx, Ordering::Relaxed);
        HOOK_IS_REVERSE.store(true, Ordering::Relaxed);
        HOOK_MODE.store(HOOK_MODE_LOCKED_GEAR, Ordering::Release);

        let (mut cmd_throttle, cmd_brake) = compute_reverse_channels(
            throttle_in,
            brake_in,
            fwd_speed,
            st.rev_limiter,
            st.rpm_ratio,
            &mut st.rev_bounce_phase,
            dt_ms,
        );
        // Real wheel-turning Reverse Clutch Creep (`KEY_THROTTLE` in `-0.22..-0.10`, zero
        // `set_velocity` sliding!) — agrees with the 60 Hz hook so neither stomps the other.
        if cmd_throttle == 0.0 && cmd_brake == 0.0 && !st.launch_bite_state.is_active(now) {
            let creep_t = compute_clutch_creep_throttle(
                st.clutch_creep,
                st.gear,
                fwd_speed,
                fwd.z,
                throttle_in,
                brake_in,
                handbrake,
                airborne,
                st.stalled,
            );
            if creep_t < 0.0 {
                cmd_throttle = creep_t;
            }
        }
        publish_ctrl_override(CTRL_OVERRIDE_FORCE, cmd_throttle, cmd_brake);
        set_vehicle_channels(
            veh.address(),
            Some(cmd_throttle),
            Some(cmd_brake),
            CHANNEL_OVERRIDE_TTL_MS,
        );
        st.was_channel_overridden = true;

        // Reverse Launch Bite (clutch-drop / N->R / reverse burnout release).
        if st.launch_bite_state.is_active(now) {
            if st.launch_bite == LaunchBiteMode::Off
                || st.launch_bite_state.dir != -1
                || throttle_in < 0.10
                || brake_in >= 0.08
                || handbrake
                || airborne
            {
                st.launch_bite_state.cancel();
                HOOK_LAUNCH_UNTIL_MS.store(0, Ordering::Release);
                HOOK_LAUNCH_DIR.store(0, Ordering::Relaxed);
            } else {
                let dv = compute_launch_bite_dv(
                    st.launch_bite,
                    st.launch_bite_state.rev_ratio,
                    throttle_in,
                    st.launch_bite_state.remaining_frac(now),
                    -fwd_speed,
                    true,
                    dt,
                );
                if dv > 0.001 {
                    let boosted = Vec3::new(
                        vel.x - fwd.x * dv,
                        vel.y - fwd.y * dv,
                        vel.z - fwd.z * dv,
                    );
                    let _ = veh.set_velocity(boosted);
                }
            }
        }
    } else {
        st.prev_decoupled_speed = None;
        // Forward gears (`1..=top_gear`):
        // Physics hook locks `CTransmission` to the exact selected gear index!
        // All acceleration, torque, top speed per gear, shift points, and downshift RPM blips
        // come 100% from GTA VI's real `CTransmission` ratios and `CEngine`.
        HOOK_FREE_REV_ACTIVE.store(false, Ordering::Release);
        HOOK_FREE_REV_THROTTLE_BITS.store(0, Ordering::Relaxed);
        HOOK_FREE_REV_OMEGA_BITS.store(0, Ordering::Relaxed);
        if auto_range {
            let top = st.auto_sel.range_top(st.top_gear).unwrap_or(1);
            HOOK_AUTO_RANGE_TOP.store(top as i32, Ordering::Relaxed);
            HOOK_IS_REVERSE.store(false, Ordering::Relaxed);
            HOOK_MODE.store(HOOK_MODE_AUTO_RANGE, Ordering::Release);
        } else {
            let g_idx = st.engine_gear_index(st.gear);
            HOOK_TARGET_GEAR.store(g_idx, Ordering::Relaxed);
            HOOK_IS_REVERSE.store(false, Ordering::Relaxed);
            HOOK_MODE.store(HOOK_MODE_LOCKED_GEAR, Ordering::Release);
        }

        match compute_forward_channel_plan(
            throttle_in,
            brake_in,
            fwd_speed,
            st.rev_limiter,
            st.rpm_ratio,
            &mut st.rev_bounce_phase,
            dt_ms,
        ) {
            ForwardChannelPlan::Burnout { throttle, brake } => {
                // Both brake & throttle held together in a forward gear: pass BOTH cleanly so
                // GTA VI's native burnout physics spin the rear tires!
                publish_ctrl_override(CTRL_OVERRIDE_FORCE, throttle, brake);
                set_vehicle_channels(
                    veh.address(),
                    Some(throttle),
                    Some(brake),
                    CHANNEL_OVERRIDE_TTL_MS,
                );
                st.was_channel_overridden = true;
            }
            ForwardChannelPlan::PreventAutoReverse { brake } => {
                // Stopped + brake ONLY: prevent GTA VI's arcade auto-reverse in a forward gear.
                publish_ctrl_override(CTRL_OVERRIDE_FORCE, 0.0, brake);
                set_vehicle_channels(
                    veh.address(),
                    Some(0.0),
                    Some(brake),
                    CHANNEL_OVERRIDE_TTL_MS,
                );
                st.was_channel_overridden = true;
            }
            ForwardChannelPlan::RevLimiterCut => {
                publish_ctrl_override(CTRL_OVERRIDE_THROTTLE_ONLY, 0.0, 0.0);
                set_vehicle_channels(veh.address(), Some(0.0), None, CHANNEL_OVERRIDE_TTL_MS);
                st.was_channel_overridden = true;
            }
            ForwardChannelPlan::PassThrough => {
                // 1. Forward Launch Bite (clutch-drop, N -> 1st rev-launch, or burnout release).
                let mut launch_driving = false;
                if st.launch_bite_state.is_active(now) {
                    if st.launch_bite == LaunchBiteMode::Off
                        || st.launch_bite_state.dir != 1
                        || st.gear != 1
                        || throttle_in < 0.10
                        || brake_in >= 0.08
                        || handbrake
                        || airborne
                    {
                        st.launch_bite_state.cancel();
                        HOOK_LAUNCH_UNTIL_MS.store(0, Ordering::Release);
                        HOOK_LAUNCH_DIR.store(0, Ordering::Relaxed);
                    } else {
                        launch_driving = true;
                        let drive_t = throttle_in.max(0.95).clamp(0.0, 1.0);
                        publish_ctrl_override(CTRL_OVERRIDE_FORCE, drive_t, 0.0);
                        set_vehicle_channels(
                            veh.address(),
                            Some(drive_t),
                            Some(0.0),
                            CHANNEL_OVERRIDE_TTL_MS,
                        );
                        st.was_channel_overridden = true;

                        let dv = compute_launch_bite_dv(
                            st.launch_bite,
                            st.launch_bite_state.rev_ratio,
                            throttle_in,
                            st.launch_bite_state.remaining_frac(now),
                            fwd_speed,
                            false,
                            dt,
                        );
                        if dv > 0.001 {
                            let boosted = Vec3::new(
                                vel.x + fwd.x * dv,
                                vel.y + fwd.y * dv,
                                vel.z + fwd.z * dv,
                            );
                            let _ = veh.set_velocity(boosted);
                        }
                    }
                }

                if !launch_driving {
                    // Preserve active 60 Hz wheel-turning 1st-gear Clutch Creep (`KEY_THROTTLE` in
                    // `0.10..0.22`) instead of stomping it back to `CTRL_OVERRIDE_OFF`!
                    let creep_t = if st.gear == 1 && !auto_range {
                        compute_clutch_creep_throttle(
                            st.clutch_creep,
                            st.gear,
                            fwd_speed,
                            fwd.z,
                            throttle_in,
                            brake_in,
                            handbrake,
                            airborne,
                            st.stalled,
                        )
                    } else {
                        0.0
                    };
                    if creep_t > 0.0 {
                        publish_ctrl_override(CTRL_OVERRIDE_FORCE, creep_t, 0.0);
                        set_vehicle_channels(
                            veh.address(),
                            Some(creep_t),
                            Some(0.0),
                            CHANNEL_OVERRIDE_TTL_MS,
                        );
                        st.was_channel_overridden = true;
                    } else if !HOOK_CREEP_ACTIVE.load(Ordering::Acquire) {
                        publish_ctrl_override(CTRL_OVERRIDE_OFF, 0.0, 0.0);
                        if st.was_channel_overridden {
                            clear_vehicle_channel_override(veh.address(), throttle_in, brake_in);
                            st.was_channel_overridden = false;
                        }
                    }

                    // 2. High-RPM Engine Braking (with ~600 ms downshift compression surge).
                    let surge_frac = if now < st.downshift_surge_until {
                        (st.downshift_surge_until.saturating_sub(now) as f32
                            / DOWNSHIFT_SURGE_MS as f32)
                            .clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    let decel = compute_engine_braking_decel(
                        st.engine_braking,
                        st.gear,
                        st.rpm,
                        st.idle_rpm,
                        st.redline_rpm,
                        fwd_speed,
                        throttle_in,
                        brake_in,
                        handbrake,
                        airborne,
                        surge_frac,
                        dt,
                    );
                    if decel > 0.001 {
                        let damped = Vec3::new(
                            vel.x - fwd.x * decel,
                            vel.y - fwd.y * decel,
                            vel.z - fwd.z * decel,
                        );
                        let _ = veh.set_velocity(damped);
                    }
                }
            }
        }
    }

    // v0.4.20: Jake brake sound (louder, layered exhaust backfire pulses while it brakes)
    // and one log line per brake with the speed it took off.
    {
        let jake_on = HOOK_JAKE_ACTIVE.load(Ordering::Acquire);
        if jake_on {
            if !st.jake_was_active {
                st.jake_pops = 0;
                st.jake_last_pop_ms = 0;
                viper::log!(
                    "manual-transmission: jake brake on: {} gear={} rpm={:.0} speed={:.1} m/s",
                    st.jake_brake.label(),
                    st.gear,
                    st.rpm,
                    f32::from_bits(HOOK_JAKE_START_SPEED_BITS.load(Ordering::Relaxed))
                );
            }
            if st.jake_sound && (st.jake_last_pop_ms == 0 || now.saturating_sub(st.jake_last_pop_ms) >= JAKE_POP_MS) {
                st.jake_last_pop_ms = now;
                let layers = trigger_jake_backfire(veh.address());
                if layers > 0 {
                    st.jake_pops = st.jake_pops.saturating_add(layers);
                }
            }
        } else if st.jake_was_active {
            let ms = HOOK_JAKE_END_MS
                .load(Ordering::Relaxed)
                .saturating_sub(HOOK_JAKE_START_MS.load(Ordering::Relaxed))
                .max(1);
            let dv = f32::from_bits(HOOK_JAKE_DV_BITS.load(Ordering::Relaxed));
            let (v0, v1) = (
                f32::from_bits(HOOK_JAKE_START_SPEED_BITS.load(Ordering::Relaxed)),
                f32::from_bits(HOOK_JAKE_SPEED_BITS.load(Ordering::Relaxed)),
            );
            let secs = ms as f32 / 1000.0;
            viper::log!(
                "manual-transmission: jake brake off after {ms} ms: {v0:.1} -> {v1:.1} m/s ({:.2} m/s^2 in all, {:.2} m/s^2 of it the jake brake's {dv:.1} m/s), {} exhaust pop(s)",
                (v0 - v1) / secs,
                dv / secs,
                st.jake_pops
            );
        }
        st.jake_was_active = jake_on;
    }

    // v0.4.8: exhaust backfire on a high-rev lift-off while free-revving (Neutral / clutch in).
    {
        let free_rev_now = decoupled
            && st.free_rev_pops
            && !st.stalled
            && HOOK_MODE.load(Ordering::Acquire) == HOOK_MODE_DISENGAGED
            && HOOK_FREE_REV_ACTIVE.load(Ordering::Acquire);
        let rev_ratio = st.rpm_ratio;
        let (mut armed, mut last_pop) = (st.pop_armed, st.last_pop_ms);
        let pop = lift_off_pop_step(&mut armed, &mut last_pop, now, free_rev_now, throttle_in, rev_ratio);
        st.pop_armed = armed;
        st.last_pop_ms = last_pop;
        if pop {
            let fired = trigger_exhaust_backfire(veh.address());
            let n = POP_SEQ.fetch_add(1, Ordering::Relaxed) + 1;
            viper::log!(
                "manual-transmission: free-rev pop #{n}: rpm={:.0} rev_ratio={:.2} gear={} clutch={} fired={fired}",
                st.rpm,
                rev_ratio,
                st.gear,
                clutch_held as u8
            );
        }
    }

    // Update Scaleform HUD badge & telemetry.
    let status = if now < st.grind_until {
        HUD_STATUS_GRIND
    } else if clutch_held {
        HUD_STATUS_CLUTCH
    } else {
        HUD_STATUS_MT
    };
    st.update_hud(g, now, fwd_speed, status);

    Ok(Flow::Continue)
}

fn sync_tick_task(g: &Game<'_>, state: &Rc<RefCell<State>>) {
    let (enabled, old_task) = {
        let mut st = state.borrow_mut();
        (st.enabled, st.tick_task.take())
    };
    if let Some(id) = old_task {
        g.cancel(id);
    }
    if enabled {
        let s = Rc::clone(state);
        let id = g.every(TICK_MS, move |g| simulation_tick(g, &s));
        state.borrow_mut().tick_task = Some(id);
    } else {
        let mut st = state.borrow_mut();
        st.hide_hud(g);
        if st.stalled {
            if let Ok(me) = g.player() {
                if let Ok(Some(v)) = me.vehicle() {
                    let _ = v.set_engine_on(true, true, false);
                }
            }
        }
        st.reset_vehicle_state();
    }
}

// ---------------------------------------------------------------------------
// Mod Menu
// ---------------------------------------------------------------------------

/// v0.4.10 menu label for `ROLL_COAL_*`.
fn roll_coal_label(mode: u8) -> &'static str {
    match mode {
        ROLL_COAL_OFF => "Off",
        ROLL_COAL_FREE_REV => "Free-rev only",
        _ => "Load-based",
    }
}

struct MtMenu {
    state: Rc<RefCell<State>>,
}

impl MtMenu {
    fn item_row(&self, item: Item) -> Row {
        let st = self.state.borrow();
        let ps = PS_NAMES.load(Ordering::Relaxed);
        match item {
            Item::Enabled => Row::toggle("Manual Transmission", st.enabled)
                    .description("Master toggle for real gearbox manual shifting in ground vehicles"),
            Item::ClutchMode => Row::action("Clutch Mode")
                    .detail(st.clutch_mode.label())
                    .description("Auto Clutch shifts seamlessly; Manual Clutch requires Left Shift or Clutch action"),
            Item::AutoClutchArmed => Row::toggle("Auto-Clutch While Armed", st.auto_clutch_armed)
                    .description(if ps {
                        "While holding or aiming a weapon (L1): Auto Clutch, clutch input ignored, drive-by aim/fire/reload never blocked (the L1/R1 shift preset pauses while armed). Off: R1/L1 still never work as the clutch while armed"
                    } else {
                        "While holding or aiming a weapon (LB): Auto Clutch, clutch input ignored, drive-by aim/fire/reload never blocked (the LB/RB shift preset pauses while armed). Off: RB/LB still never work as the clutch while armed"
                    }),
            Item::TrafficPatient => Row::toggle("Patient Traffic Behind You", traffic::ENABLED.load(Ordering::Relaxed))
                    .description("AI cars queued behind your stopped car wait like they wait behind another AI car (red lights, stop signs, jams) instead of pulling around you or nudging into you. Works with the gearbox on or off"),
            Item::TrafficPatience => Row::action("Their Patience")
                    .detail(traffic::patience_label(traffic::PATIENCE_S.load(Ordering::Relaxed)))
                    .description("How long they wait behind you before they may go around (so a car you leave parked in a lane does not block the road forever)"),
            Item::ShowHud => Row::toggle("Show Gear & RPM HUD", st.show_hud)
                    .description("Bottom-right Scaleform gear, live CEngine tachometer, and speed overlay"),
            Item::SpeedUnits => Row::action("Speed Units")
                    .detail(st.speed_units.label())
                    .description("Switch HUD speed display between MPH and KM/H"),
            Item::RevLimiter => Row::toggle("Rev Limiter Bounce", st.rev_limiter)
                    .description("Punchy fuel-cut bounce at the vehicle's real engine redline"),
            Item::ShiftThrottleCut => Row::toggle("Shift Throttle Cut", st.shift_throttle_cut)
                    .description("Brief automatic throttle cut on upshifts; turn Off for full manual throttle / rev-matching"),
            Item::EngineBraking => Row::action("Engine Braking")
                    .detail(st.engine_braking.label())
                    .description("High-RPM compression braking on lift-off & downshifts (Off / Normal / Strong)"),
            Item::ClutchCreep => Row::action("Clutch Creep")
                    .detail(st.clutch_creep.label())
                    .description("Off-throttle clutch creep in 1st & Reverse (Off / Gentle / Normal / Strong)"),
            Item::LaunchBite => Row::action("Clutch Bite / Launch")
                    .detail(st.launch_bite.label())
                    .description("Preserves RPM & delivers punchy launch bite on clutch-drop, N->1st rev-launch, and burnout release"),
            Item::StallEngine => Row::toggle("Stall Engine (Manual Clutch)", st.stall_engine)
                    .description("Releasing clutch at low RPM in gear stalls engine; press throttle in N/clutch to restart"),
            Item::KbPreset => Row::action("Keyboard Preset")
                    .detail(st.kb_preset.label())
                    .description("Switch shift keys in-game; custom per-key bindings can also be edited in VIper Launcher -> Key Bindings"),
            Item::CtrlPreset => Row::action("Controller Shift Preset")
                    .detail(st.ctrl_preset.label(ps))
                    .description(if ps {
                        "Controller buttons for shifting (Circle/Square suppresses short-tap cam/melee; hold >300ms still works)"
                    } else {
                        "Controller buttons for shifting (B/X suppresses short-tap cam/melee; hold >300ms still works)"
                    }),
            Item::CtrlClutch => Row::action("Controller Clutch")
                    .detail(st.ctrl_clutch.label(ps))
                    .description(if ps {
                        "Hold-to-clutch button on controller (L1 pairs well with Circle/Square shifting)"
                    } else {
                        "Hold-to-clutch button on controller (LB pairs well with B/X shifting)"
                    }),
            Item::ResetNeutral => Row::action("Reset to Neutral")
                    .detail(format!("Now: {}", st.hud_gear().1))
                    .description("Immediately shift the active vehicle into Neutral (N)"),
            Item::TransMode => Row::action("Transmission Mode")
                    .detail(st.trans_mode.label())
                    .description("Manual gears, or an automatic selector P R N D 2 1: shift up moves one notch toward 1, shift down toward P (P only when stopped). D shifts itself, 2 holds 1st-2nd, 1 holds 1st. Keybind: transmission_mode (End)"),
            Item::StartGear => Row::action("Starting Gear")
                    .detail(st.start_gear.label())
                    .description(if ps {
                        "Gear for a car that wasn't left running (unstarted, after loads/cutscenes). A car left running (double-tap Triangle) keeps its gear"
                    } else {
                        "Gear for a car that wasn't left running (unstarted, after loads/cutscenes). A car left running (double-tap Y) keeps its gear"
                    }),
            Item::FreeRevPops => Row::toggle("Exhaust Pops in Neutral / Clutch-In", st.free_rev_pops)
                    .description("The game's exhaust backfire when you lift off the throttle at high revs while free-revving in Neutral or with the clutch in"),
            Item::RollCoal => Row::action("Roll Coal")
                    .detail(roll_coal_label(st.roll_coal))
                    .description("Black exhaust smoke. Load-based: smoke grows with engine load (hard acceleration, uphill, launches, high revs in a low gear, and free-revving in Neutral / clutch-in); light cruising gives none, lifting off clears it. Free-rev only: smoke only while free-revving, the game's own smoke in gear. Off: the game's own smoke. Which vehicles smoke comes from the game's vehicle effect data; the car's real throttle is never changed"),
            Item::SmokeIntensity => Row::action("Smoke Intensity")
                    .detail(format!("{}%", st.smoke_intensity))
                    .description("Scales the roll-coal smoke (25% to 200%). Above 100% the smoke reaches full at a lower engine load"),
            Item::RangeSplit => {
                let detail = if st.range_policy == range::RS_AUTO {
                    if st.active_veh.is_some() {
                        format!("Auto ({})", range::fit_short_label(st.range_mode))
                    } else {
                        String::from("Auto (Per Car)")
                    }
                } else {
                    String::from(range::policy_label(st.range_policy))
                };
                Row::action("Range / Splitter")
                    .detail(detail)
                    .description("Auto (Per Car): off-roaders get Range, heavy trucks get Splitter, Phantom gets Both, and cars keep shop upgrades. Cycle to override globally. Keys: L / K / Y")
            }
            Item::GearboxShop => {
                let detail = if st.active_veh.is_some() {
                    let fit = range::fit_short_label(st.active_fitted_box());
                    let jake = if st.active_fitted_jake() { "+Jake" } else { "" };
                    let custom = st.active_installed_fit().is_some() || st.active_installed_jake().is_some();
                    if custom {
                        format!("{fit}{jake} (Installed)")
                    } else {
                        format!("{fit}{jake} (Stock)")
                    }
                } else {
                    String::from("Not in car")
                };
                Row::submenu("Buy Gearbox / Jake Upgrade (This Car)")
                    .detail(detail)
                    .description("Buy and install Range, Splitter, Range + Splitter, or Jake Brake on your current vehicle using wallet cash. Saved per vehicle (model + license plate)")
            }
            Item::BuyRange => {
                let (detail, desc) = shop_row_text(&st, range::RS_RANGE);
                Row::action("Install Range Box (High / Low)").detail(detail).description(desc)
            }
            Item::BuySplitter => {
                let (detail, desc) = shop_row_text(&st, range::RS_SPLIT);
                Row::action("Install Splitter").detail(detail).description(desc)
            }
            Item::BuyBoth => {
                let (detail, desc) = shop_row_text(&st, range::RS_BOTH);
                Row::action("Install Range + Splitter").detail(detail).description(desc)
            }
            Item::BuyJakeBrake => {
                let (detail, desc) = jake_shop_row_text(&st);
                Row::action("Install Jake Brake").detail(detail).description(desc)
            }
            Item::RemoveUpgrade => {
                let has_bought = st.active_veh.is_some() && st.active_installed_fit().is_some();
                let detail = if has_bought {
                    format!("Back to {}", range::fit_short_label(st.active_default_fit))
                } else {
                    String::from("Stock")
                };
                Row::action("Restore Stock Gearbox")
                    .detail(detail)
                    .description("Remove a purchased Range / Splitter upgrade from this vehicle and return to its factory fit (free)")
            }
            Item::RemoveJakeBrake => {
                let has_bought = st.active_veh.is_some() && st.active_installed_jake().is_some();
                let detail = if has_bought {
                    String::from(if st.active_default_jake { "Back to Stock" } else { "Remove" })
                } else {
                    String::from("Stock")
                };
                Row::action("Remove Jake Brake")
                    .detail(detail)
                    .description("Remove a purchased Jake Brake from this vehicle and return to its factory fit (free)")
            }
            Item::RangeNoClutch => Row::toggle("Range Shift Without Clutch", st.range_no_clutch)
                .description("Off: with Manual Clutch the range only changes with the clutch in or in Neutral (otherwise GRIND). On: it changes any time. Auto Clutch always dips the clutch for it. The splitter never needs the clutch"),
            Item::RangePad => Row::action("Range Button")
                .detail(st.range_pad.label())
                .description("Controller button for the range (with Range / Splitter on). D-Pad Left works on a short tap, so holding it still opens the vehicle menu. D-Pad Right / Down keep the game's radio and lights on that button blocked while you use it"),
            Item::SplitPad => Row::action("Splitter Button")
                .detail(st.split_pad.label())
                .description("Controller button for the splitter (with Range / Splitter on). D-Pad Down is skipped while the shift preset is D-Pad Up / Down"),
            Item::CyclePad => Row::action("Range Mode Button")
                .detail(st.cycle_pad.label())
                .description("Controller button that cycles Range / Splitter (Auto, Off, Range, Splitter, Range + Splitter), like the range_mode key (Y). Off by default; it can't share the Range or Splitter button, and D-Pad Down is skipped while the shift preset is D-Pad Up / Down"),
            Item::JakeBrake => {
                let detail = if st.jake_policy == range::JAKE_POLICY_AUTO {
                    if st.active_veh.is_some() {
                        if st.active_fitted_jake() {
                            format!("Auto ({})", st.jake_strength.label())
                        } else {
                            String::from("Auto (None)")
                        }
                    } else {
                        String::from("Auto (Per Car)")
                    }
                } else {
                    String::from(range::jake_policy_label(st.jake_policy))
                };
                Row::action("Jake Brake")
                    .detail(detail)
                    .description("Auto (Per Car): heavy splitter trucks & Phantom have it by default, and any car keeps a purchased Jake Brake. Cycle to force Off or Always On globally")
            }
            Item::JakeStrength => Row::action("Jake Brake Strength")
                .detail(st.jake_strength.label())
                .description("Compression braking force when Jake Brake is active (off-throttle in gear >= 30% revs, holds to 24%). Stacks with Engine Braking: Light / Medium / Strong"),
            Item::JakeSound => Row::toggle("Jake Brake Sound", st.jake_sound)
                .description("While the Jake brake is working, fires louder, layered exhaust backfire pulses (+12 dB, 2 layers every ~0.4 s)"),
            Item::ProbeControls => Row::toggle("Log Controls", PROBE_CONTROLS.load(Ordering::Relaxed))
                .description("Writes which game controls read as held to the mod's log whenever they change (for bug reports about buttons). Not saved: off at the next start"),
            Item::Status => Row::action("Status")
                .detail(format!(
                    "Gear {}, {}{}",
                    st.hud_gear().1,
                    st.trans_mode.label(),
                    if st.active_trans != 0 {
                        String::from(", car hooked")
                    } else if let Some(r) = st.off_reason {
                        format!(", off: {r}")
                    } else {
                        String::new()
                    }
                ))
                .description("What the mod sees now: the gear it holds, the transmission mode, and whether the car you drive is under its control"),
        }
    }

    fn build_rows(&self, page: u32) -> Vec<Row> {
        let mut rows: Vec<Row> = page_items(page).iter().map(|&i| self.item_row(i)).collect();
        if page == PAGE_MAIN {
            for (_, title) in GROUPS {
                rows.push(Row::submenu(title));
            }
        }
        rows
    }

    fn build_page(&self, page: u32) -> Page {
        let title = if page == PAGE_SHOP {
            String::from("Buy Gearbox Upgrade")
        } else {
            match GROUPS.iter().find(|(p, _)| *p == page) {
                Some((_, t)) => String::from(*t),
                None => format!("Manual Transmission v{}", MOD_VERSION),
            }
        };
        Page::new(page, title, self.build_rows(page))
    }
}

/// Formats the right-hand detail & footer description for a `PAGE_SHOP` purchase row.
fn shop_row_text(st: &State, target: u8) -> (String, String) {
    if st.active_veh.is_none() || st.active_model == 0 {
        return (
            String::from("Get in car"),
            String::from("Get into a ground vehicle to buy and install a persistent gearbox upgrade on it."),
        );
    }
    let cur = st.active_fitted_box();
    let car = st.active_car_label();
    let part = range::fit_short_label(target);
    match range::upgrade_cost(cur, target) {
        None => {
            let tag = if st.active_installed_fit().is_some() {
                "Installed"
            } else {
                "Stock"
            };
            (
                String::from(tag),
                format!("{car} already has {part} fitted ({tag})."),
            )
        }
        Some(cost) => {
            let price = range::format_dollars(cost);
            (
                price.clone(),
                format!(
                    "Buy {part} for {car} ({price} from wallet cash). Remembered per vehicle (model + plate) across reloads and re-streaming."
                ),
            )
        }
    }
}

/// Formats the right-hand detail & footer description for `Item::BuyJakeBrake` on `PAGE_SHOP`.
fn jake_shop_row_text(st: &State) -> (String, String) {
    if st.active_veh.is_none() || st.active_model == 0 {
        return (
            String::from("Get in car"),
            String::from("Get into a ground vehicle to buy and install a persistent Jake Brake on it."),
        );
    }
    let car = st.active_car_label();
    match range::jake_upgrade_cost(st.active_fitted_jake()) {
        None => {
            let tag = if st.active_installed_jake().is_some() {
                "Installed"
            } else {
                "Stock"
            };
            (
                String::from(tag),
                format!("{car} already has a Jake Brake fitted ({tag})."),
            )
        }
        Some(cost) => {
            let price = range::format_dollars(cost);
            (
                price.clone(),
                format!(
                    "Buy a Jake Brake for {car} ({price} from wallet cash). Remembered per vehicle (model + plate) across reloads and re-streaming."
                ),
            )
        }
    }
}

impl MenuHandler for MtMenu {
    fn open(&mut self, g: &Game<'_>) -> Result<Page> {
        // v0.4.17: opening the menu re-arms a drive tick that went quiet while the mod is on.
        let enabled = self.state.try_borrow().map(|st| st.enabled).unwrap_or(false);
        let last = SIM_TICK_MS.load(Ordering::Relaxed);
        if enabled && last != 0 && sys::now_ms().saturating_sub(last) > TICK_STALE_MS {
            rearm(g, &self.state, "menu opened while the drive tick was not running");
        }
        Ok(self.build_page(PAGE_MAIN))
    }

    fn tick(&mut self, _g: &Game<'_>, menu: &mut Menu) {
        // Keep live-status pages (Debug, Gearbox, Shop) current while open.
        if let Some(page) = menu.page_mut() {
            if matches!(page.id, PAGE_DEBUG | PAGE_GEARBOX | PAGE_SHOP) {
                let rows = self.build_rows(page.id);
                if rows != page.rows {
                    page.set_rows(rows);
                }
            }
        }
    }

    fn event(&mut self, g: &Game<'_>, menu: &mut Menu, ev: Event) -> Result<()> {
        if let Event::Selected { page: PAGE_MAIN, row } = ev {
            if let Some((page, _)) = group_at(row) {
                menu.push(self.build_page(page));
                return Ok(());
            }
        }
        if let Event::Selected { page: PAGE_GEARBOX, row } = ev {
            if item_at(PAGE_GEARBOX, row) == Some(Item::GearboxShop) {
                menu.push(self.build_page(PAGE_SHOP));
                return Ok(());
            }
        }
        let mut need_sync = false;
        {
            let mut st = self.state.borrow_mut();
            match ev {
                Event::Toggled { page, row, on } => match item_at(page, row) {
                    Some(Item::ProbeControls) => {
                        PROBE_CONTROLS.store(on, Ordering::Relaxed);
                        viper::log!("debug: control logging {}", if on { "on" } else { "off" });
                    }
                    Some(Item::Enabled) => {
                        st.enabled = on;
                        need_sync = true;
                    }
                    Some(Item::AutoClutchArmed) => {
                        st.auto_clutch_armed = on;
                        HOOK_AUTO_CLUTCH_ARMED.store(on, Ordering::Relaxed);
                        if on && driver_armed_now(sys::now_ms()) {
                            st.clutch_latch_until = 0;
                            HOOK_CLUTCH_LATCH_UNTIL_MS.store(0, Ordering::Relaxed);
                            HOOK_CTRL_CLUTCH_HELD.store(false, Ordering::Relaxed);
                            HOOK_ANY_CLUTCH_HELD.store(false, Ordering::Relaxed);
                        }
                    }
                    Some(Item::ShowHud) => {
                        st.show_hud = on;
                        if !st.show_hud {
                            st.hide_hud(g);
                        }
                    }
                    Some(Item::RevLimiter) => {
                        st.rev_limiter = on;
                    }
                    Some(Item::ShiftThrottleCut) => {
                        st.shift_throttle_cut = on;
                        HOOK_SHIFT_THROTTLE_CUT.store(on, Ordering::Relaxed);
                        if !on {
                            st.shift_cut_until = 0;
                            HOOK_SHIFT_CUT_UNTIL_MS.store(0, Ordering::Relaxed);
                        }
                    }
                    Some(Item::StallEngine) => {
                        st.stall_engine = on;
                    }
                    Some(Item::TrafficPatient) => {
                        traffic::ENABLED.store(on, Ordering::Relaxed);
                    }
                    Some(Item::FreeRevPops) => {
                        st.free_rev_pops = on;
                        st.pop_armed = false;
                    }
                    Some(Item::RangeNoClutch) => {
                        st.range_no_clutch = on;
                        st.publish_range_settings();
                    }
                    _ => return Ok(()),
                },
                Event::Selected { page, row } => match item_at(page, row) {
                    Some(Item::ClutchMode) => {
                        st.clutch_mode = st.clutch_mode.toggle();
                        HOOK_MANUAL_CLUTCH.store(st.clutch_mode == ClutchMode::Manual, Ordering::Relaxed);
                        st.stall_accum_ms = 0;
                        if st.clutch_mode == ClutchMode::Auto && st.stalled {
                            st.stalled = false;
                            if let Ok(me) = g.player() {
                                if let Ok(Some(v)) = me.vehicle() {
                                    let _ = v.set_engine_on(true, true, false);
                                }
                            }
                        }
                    }
                    Some(Item::SpeedUnits) => {
                        st.speed_units = st.speed_units.toggle();
                        HOOK_HUD_SPEED_UNITS.store(st.speed_units as u8, Ordering::Relaxed);
                    }
                    Some(Item::EngineBraking) => {
                        st.engine_braking = st.engine_braking.next();
                    }
                    Some(Item::RollCoal) => {
                        st.roll_coal = (st.roll_coal + 2) % 3;
                        ROLL_COAL_MODE.store(st.roll_coal, Ordering::Relaxed);
                    }
                    Some(Item::SmokeIntensity) => {
                        let i = SMOKE_INTENSITY_STEPS.iter().position(|&v| v == st.smoke_intensity).unwrap_or(3);
                        st.smoke_intensity = SMOKE_INTENSITY_STEPS[(i + 1) % SMOKE_INTENSITY_STEPS.len()];
                        SMOKE_INTENSITY_PCT.store(st.smoke_intensity, Ordering::Relaxed);
                    }
                    Some(Item::ClutchCreep) => {
                        st.clutch_creep = st.clutch_creep.next();
                        HOOK_CLUTCH_CREEP_MODE.store(st.clutch_creep as u8, Ordering::Relaxed);
                        if st.clutch_creep == ClutchCreepMode::Off {
                            HOOK_CREEP_ACTIVE.store(false, Ordering::Release);
                        }
                    }
                    Some(Item::LaunchBite) => {
                        st.launch_bite = st.launch_bite.next();
                        HOOK_LAUNCH_BITE_MODE.store(st.launch_bite as u8, Ordering::Relaxed);
                        if st.launch_bite == LaunchBiteMode::Off {
                            st.launch_bite_state.cancel();
                            HOOK_LAUNCH_UNTIL_MS.store(0, Ordering::Release);
                            HOOK_LAUNCH_DIR.store(0, Ordering::Relaxed);
                        }
                    }
                    Some(Item::KbPreset) => {
                        st.kb_preset = st.kb_preset.next();
                        st.prev_kb_preset_up = false;
                        st.prev_kb_preset_down = false;
                        st.kb_up_down_since = 0;
                        st.kb_down_down_since = 0;
                    }
                    Some(Item::CtrlPreset) => {
                        st.ctrl_preset = st.ctrl_preset.next();
                        st.prev_ctrl_up = false;
                        st.prev_ctrl_down = false;
                        st.ctrl_up_down_since = 0;
                        st.ctrl_down_down_since = 0;
                        if st.ctrl_preset == ControllerPreset::CircleSquare
                            && st.ctrl_clutch == ControllerClutch::Off
                        {
                            st.ctrl_clutch = ControllerClutch::LbL1;
                        } else if st.ctrl_preset == ControllerPreset::LbRb
                            && matches!(
                                st.ctrl_clutch,
                                ControllerClutch::LbL1 | ControllerClutch::RbR1
                            )
                        {
                            st.ctrl_clutch = ControllerClutch::Off;
                        }
                        HOOK_CTRL_PRESET.store(st.ctrl_preset as u8, Ordering::Relaxed);
                        HOOK_CTRL_CLUTCH.store(st.ctrl_clutch as u8, Ordering::Relaxed);
                        reset_physics_ctrl_state();
                    }
                    Some(Item::CtrlClutch) => {
                        st.ctrl_clutch = st.ctrl_clutch.next();
                        HOOK_CTRL_CLUTCH.store(st.ctrl_clutch as u8, Ordering::Relaxed);
                        HOOK_CTRL_CLUTCH_HELD.store(false, Ordering::Relaxed);
                    }
                    Some(Item::TransMode) => {
                        st.trans_mode = st.trans_mode.toggle();
                        apply_trans_mode_switch(&mut st);
                    }
                    Some(Item::StartGear) => {
                        st.start_gear = st.start_gear.toggle();
                    }
                    Some(Item::RangeSplit) => {
                        st.range_policy = range::next_policy(st.range_policy);
                        st.refresh_active_range_mode();
                    }
                    Some(Item::BuyRange) => {
                        st.buy_gearbox_upgrade(g, range::RS_RANGE);
                    }
                    Some(Item::BuySplitter) => {
                        st.buy_gearbox_upgrade(g, range::RS_SPLIT);
                    }
                    Some(Item::BuyBoth) => {
                        st.buy_gearbox_upgrade(g, range::RS_BOTH);
                    }
                    Some(Item::BuyJakeBrake) => {
                        st.buy_jake_brake(g);
                    }
                    Some(Item::RemoveUpgrade) => {
                        st.remove_gearbox_upgrade(g);
                    }
                    Some(Item::RemoveJakeBrake) => {
                        st.remove_jake_brake(g);
                    }
                    Some(Item::RangePad) => {
                        st.range_pad = st
                            .range_pad
                            .next(st.split_pad, st.ctrl_preset == ControllerPreset::DpadUpDown);
                        if st.cycle_pad != range::PadButton::Off
                            && (st.cycle_pad == st.range_pad || st.cycle_pad == st.split_pad)
                        {
                            st.cycle_pad = range::PadButton::Off;
                        }
                        st.publish_range_settings();
                    }
                    Some(Item::CyclePad) => {
                        st.cycle_pad = st.cycle_pad.next_avoiding(
                            st.range_pad,
                            st.split_pad,
                            st.ctrl_preset == ControllerPreset::DpadUpDown,
                        );
                        st.publish_range_settings();
                    }
                    Some(Item::JakeBrake) => {
                        st.jake_policy = range::next_jake_policy(st.jake_policy);
                        st.refresh_active_jake_mode();
                    }
                    Some(Item::JakeStrength) => {
                        st.jake_strength = st.jake_strength.next_strength();
                        st.refresh_active_jake_mode();
                    }
                    Some(Item::JakeSound) => {
                        st.jake_sound = !st.jake_sound;
                    }
                    Some(Item::TrafficPatience) => {
                        let next = traffic::next_patience(traffic::PATIENCE_S.load(Ordering::Relaxed));
                        traffic::PATIENCE_S.store(next, Ordering::Relaxed);
                    }
                    Some(Item::SplitPad) => {
                        st.split_pad = st
                            .split_pad
                            .next(st.range_pad, st.ctrl_preset == ControllerPreset::DpadUpDown);
                        if st.cycle_pad != range::PadButton::Off
                            && (st.cycle_pad == st.range_pad || st.cycle_pad == st.split_pad)
                        {
                            st.cycle_pad = range::PadButton::Off;
                        }
                        st.publish_range_settings();
                    }
                    Some(Item::ResetNeutral) => {
                        st.gear = 0;
                        st.auto_sel = AutoSel::N;
                        HOOK_LOGICAL_GEAR.store(0, Ordering::Relaxed);
                        st.stall_accum_ms = 0;
                        if st.active_trans != 0 {
                            HOOK_FREE_REV_THROTTLE_BITS.store(0, Ordering::Relaxed);
                            HOOK_FREE_REV_ACTIVE.store(true, Ordering::Release);
                            HOOK_MODE.store(HOOK_MODE_DISENGAGED, Ordering::Release);
                        }
                    }
                    _ => return Ok(()),
                },
                _ => return Ok(()),
            }
            st.save(g);
        }

        if need_sync {
            // v0.4.17: switching it on re-arms everything (hook, car state, tick), not just the tick.
            if self.state.borrow().enabled {
                rearm(g, &self.state, "switched on in the menu");
            } else {
                sync_tick_task(g, &self.state);
            }
        }

        if let Some(page) = menu.page_mut() {
            let rows = self.build_rows(page.id);
            page.set_rows(rows);
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Mod Registration
// ---------------------------------------------------------------------------

fn register(m: &mut Mod) {
    m.author("VIper")
        .description("Manual Transmission: real GTA VI gearbox & clutch hook (R/N/1-8), genuine downshift RPM blips, free-revving Neutral, Auto/Manual clutch, and live CEngine Scaleform HUD");

    let state = Rc::new(RefCell::new(State::new()));
    // Test hook, off by default: logs which game controls read as held (see `probe.rs`).
    let probe_on = m.setting_bool("probe_controls").unwrap_or(false);

    // Standardized Mod Menu (auto-assigned free F5–F12 key in VIper Key Bindings).
    m.mod_menu(MtMenu {
        state: Rc::clone(&state),
    });

    // Rebindable shifting & clutch actions (all customizable in VIper → Key Bindings).
    // Include `Shift+PageUp` / `Shift+PageDown` alongside `PageUp` / `PageDown` so holding
    // Left Shift as the manual clutch never blocks shifting!
    {
        let s = Rc::clone(&state);
        m.action(
            "shift_up",
            [Chord::new(Key::PageUp), Chord::new(Key::PageUp).shift()],
            move |g| {
                try_shift(g, &s, 1);
                Ok(())
            },
        );
    }
    {
        let s = Rc::clone(&state);
        m.action(
            "shift_down",
            [Chord::new(Key::PageDown), Chord::new(Key::PageDown).shift()],
            move |g| {
                try_shift(g, &s, -1);
                Ok(())
            },
        );
    }
    {
        let s = Rc::clone(&state);
        m.action("clutch", Key::None, move |_g| {
            engage_clutch_latch(&s);
            Ok(())
        });
    }
    {
        let s = Rc::clone(&state);
        m.action("neutral", Key::None, move |g| {
            shift_to_neutral(g, &s);
            Ok(())
        });
    }
    {
        let s = Rc::clone(&state);
        m.action("transmission_mode", Key::End, move |g| {
            toggle_trans_mode(g, &s);
            Ok(())
        });
    }
    // v0.4.17: the range box / splitter keys are VIper actions too (0.4.15 read them from the
    // keyboard table itself); presses are applied by the next tick, like the pad buttons.
    m.action("range", Key::L, |_g| {
        if !bus::any_menu_blocking(sys::now_ms()) {
            range::queue_key_press(true);
        }
        Ok(())
    });
    m.action("splitter", Key::K, |_g| {
        if !bus::any_menu_blocking(sys::now_ms()) {
            range::queue_key_press(false);
        }
        Ok(())
    });
    // v0.4.19: cycles the range / splitter mode (Off, Range, Splitter, Both).
    {
        let s = Rc::clone(&state);
        m.action("range_mode", Key::Y, move |g| {
            cycle_range_mode(g, &s);
            Ok(())
        });
    }

    // v0.4.22: Cross-mod exports (`viper-manual-transmission`) for Universal Wheel & Pedals and
    // any future wheel, H-pattern shifter, pedal, or telemetry mod.
    {
        let s = Rc::clone(&state);
        m.export("shift_up", "() -> (gear: int, ok: bool): shift up one gear", move |g, _args| {
            let (gear, ok) = try_shift_result(g, &s, 1);
            Ok(bus::Args::new().with(gear as i64).with(ok))
        });
    }
    {
        let s = Rc::clone(&state);
        m.export("shift_down", "() -> (gear: int, ok: bool): shift down one gear", move |g, _args| {
            let (gear, ok) = try_shift_result(g, &s, -1);
            Ok(bus::Args::new().with(gear as i64).with(ok))
        });
    }
    {
        let s = Rc::clone(&state);
        m.export(
            "set_gear",
            "(gear: int) -> (gear: int, ok: bool): select gear directly (-1=R, 0=N, 1..8)",
            move |g, args| {
                let req = args.int(0).unwrap_or(0).clamp(-1, 8) as i8;
                let (gear, ok) = try_set_gear(g, &s, req);
                Ok(bus::Args::new().with(gear as i64).with(ok))
            },
        );
    }
    {
        m.export(
            "set_clutch",
            "(amount: float) -> (engaged: float, disengaged: bool): set analog clutch pedal (0.0..1.0)",
            move |_g, args| {
                let amount = args.float(0).unwrap_or(0.0) as f32;
                let now = sys::now_ms();
                let (engaged, disengaged) = if bus::any_menu_blocking(now) {
                    set_ext_clutch_raw(now, 0.0)
                } else {
                    set_ext_clutch_raw(now, amount)
                };
                Ok(bus::Args::new().with(engaged).with(disengaged))
            },
        );
    }
    {
        let s = Rc::clone(&state);
        m.export(
            "toggle_mode",
            "() -> (mode: str): toggle Manual / Automatic P/R/N/D/2/1 mode",
            move |g, _args| {
                toggle_trans_mode(g, &s);
                let mode = s
                    .try_borrow()
                    .map(|st| if st.is_auto() { "auto" } else { "manual" })
                    .unwrap_or("manual");
                Ok(bus::Args::new().with(mode))
            },
        );
    }
    {
        m.export("toggle_range", "() -> (ok: bool): toggle High/Low range box", move |_g, _args| {
            let ok = !bus::any_menu_blocking(sys::now_ms());
            if ok {
                range::queue_key_press(true);
            }
            Ok(bus::Args::new().with(ok))
        });
    }
    {
        m.export("toggle_splitter", "() -> (ok: bool): toggle High/Low splitter", move |_g, _args| {
            let ok = !bus::any_menu_blocking(sys::now_ms());
            if ok {
                range::queue_key_press(false);
            }
            Ok(bus::Args::new().with(ok))
        });
    }
    {
        let s = Rc::clone(&state);
        m.export(
            "get_state",
            "() -> (enabled: bool, gear: int, top_gear: int, mode: str, clutch_mode: str): read live state",
            move |_g, _args| {
                let Ok(st) = s.try_borrow() else {
                    return Ok(bus::Args::new().with(false).with(0i64).with(6i64).with("manual").with("auto"));
                };
                let mode = if st.is_auto() { "auto" } else { "manual" };
                let clutch = if st.clutch_mode == ClutchMode::Manual { "manual" } else { "auto" };
                Ok(bus::Args::new()
                    .with(st.enabled)
                    .with(st.gear as i64)
                    .with(st.top_gear as i64)
                    .with(mode)
                    .with(clutch))
            },
        );
    }

    // Startup hook: install real CTransmission::Update & VehicleControl_SetChannel hooks,
    // load settings & resolved keybindings, start tick loop.
    {
        let s = Rc::clone(&state);
        m.on_start(move |g| {
            let hook_msg = match install_gearbox_hook() {
                Ok(HookStatus::Installed) => "installed",
                Ok(HookStatus::AlreadyPatched) => "already_patched",
                Err(e) => e,
            };
            let ctrl_hook_msg = match install_control_hook() {
                Ok(m) => m,
                Err(e) => e,
            };
            let sound_hook_msg = match install_audio_throttle_hook() {
                Ok(HookStatus::Installed) => "installed",
                Ok(HookStatus::AlreadyPatched) => "already_patched",
                Err(e) => e,
            };
            let smoke_hook_msg = match install_exhaust_fx_hook() {
                Ok(HookStatus::Installed) => "installed",
                Ok(HookStatus::AlreadyPatched) => "already_patched",
                Err(e) => e,
            };
            ensure_launcher_keybindings_seeded();
            {
                let mut st = s.borrow_mut();
                st.load(g);
                st.load_keybindings();
            }
            sync_tick_task(g, &s);
            PROBE_CONTROLS.store(probe_on, Ordering::Relaxed);
            // Patient Traffic: its own ~2 Hz tick, independent of the gearbox switch.
            {
                let mut t = traffic::Traffic::default();
                g.every(500, move |g| {
                    traffic::run(g, &mut t);
                    Ok(Flow::Continue)
                });
            }
            {
                let mut p = probe::Probe::new();
                let ws = Rc::clone(&s);
                let mut next_check = 0u64;
                g.every(16, move |g| {
                    if PROBE_CONTROLS.load(Ordering::Relaxed) {
                        p.tick(g);
                    }
                    // v0.4.17 watchdog: the drive tick must keep running while the mod is on.
                    let now = sys::now_ms();
                    if now >= next_check {
                        next_check = now + 1_000;
                        let enabled = ws.try_borrow().map(|st| st.enabled).unwrap_or(false);
                        let last = SIM_TICK_MS.load(Ordering::Relaxed);
                        if enabled && last != 0 && now.saturating_sub(last) > TICK_STALE_MS {
                            rearm(g, &ws, "watchdog: the drive tick stopped running");
                        }
                    }
                    Ok(Flow::Continue)
                });
            }
            viper::log!(
                "manual-transmission v{}: gearbox hooked={}, ctrl_hook={}, sound_hook={}, smoke_hook={}, backfire_ok={}, jake_audio_ok={}, plate_ok={} (trans_ok={}, eng_ok={}, ctrl_ok={}, lg_ok={})",
                MOD_VERSION,
                hook_msg,
                ctrl_hook_msg,
                sound_hook_msg,
                smoke_hook_msg,
                exhaust_event_verified(),
                jake_audio_verified(),
                plate_comp_verified(),
                transmission_verified(),
                engine_comp_verified(),
                vehicle_control_verified(),
                landing_gear_verified()
            );
            Ok(())
        });
    }

    // Hot-reload & unload cleanup: stop loop, restore transmission clamps, unpatch hooks,
    // restore stalled engine, and release Scaleform HUD.
    {
        let s = Rc::clone(&state);
        m.on_unload(move |g| {
            let mut st = s.borrow_mut();
            if let Some(id) = st.tick_task.take() {
                g.cancel(id);
            }
            if st.stalled {
                if let Ok(me) = g.player() {
                    if let Ok(Some(v)) = me.vehicle() {
                        let _ = v.set_engine_on(true, true, false);
                    }
                }
            }
            st.reset_vehicle_state();
            uninstall_control_hook();
            uninstall_gearbox_hook();
            uninstall_audio_throttle_hook();
            uninstall_exhaust_fx_hook();
            HOOK_HUD_VISIBLE.store(false, Ordering::Release);
            with_hud_movie_blocking(|slot| {
                if let Some(mut mv) = slot.take() {
                    let _ = mv.call("root.setVisible", &[MovieArg::Bool(false)]);
                    mv.hide();
                    // `on_unload` runs during hot-reload replacement; park the movie so the new
                    // copy adopts it cleanly without leaking a Scaleform store slot.
                    mv.park();
                }
            });
            st.hud_visible = false;
            Ok(())
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn jake_brake_only_off_throttle_in_gear_above_its_revs_and_speed() {
        use JakeBrakeMode::*;
        let d = |m, g, rev, spd, thr, hb, air, st, was| {
            compute_jake_decel(m, g, rev, spd, thr, hb, air, st, 1000, was)
        };
        // Off by default and when switched off.
        assert_eq!(JakeBrakeMode::from_i64(0), Off);
        assert_eq!(d(Off, 3, 0.9, 20.0, 0.0, false, false, false, false), 0.0);
        let on = d(Medium, 3, 0.9, 20.0, 0.0, false, false, false, false);
        assert!(on > 1.5 && on < 2.6, "{on}");
        // Throttle, Neutral / Reverse, handbrake, airborne, stalled, low revs, crawling: nothing.
        assert_eq!(d(Medium, 3, 0.9, 20.0, 0.2, false, false, false, false), 0.0);
        assert_eq!(d(Medium, 0, 0.9, 20.0, 0.0, false, false, false, false), 0.0);
        assert_eq!(d(Medium, -1, 0.9, 20.0, 0.0, false, false, false, false), 0.0);
        assert_eq!(d(Medium, 3, 0.9, 20.0, 0.0, true, false, false, false), 0.0);
        assert_eq!(d(Medium, 3, 0.9, 20.0, 0.0, false, true, false, false), 0.0);
        assert_eq!(d(Medium, 3, 0.9, 20.0, 0.0, false, false, true, false), 0.0);
        assert_eq!(d(Medium, 3, 0.2, 20.0, 0.0, false, false, false, false), 0.0);
        assert_eq!(d(Medium, 3, 0.9, 2.0, 0.0, false, false, false, false), 0.0);
        // v0.4.20 hysteresis: off until >= 30% revs, stays on down to 24% revs, off below 24%.
        assert_eq!(d(Medium, 3, 0.29, 20.0, 0.0, false, false, false, false), 0.0);
        assert!(d(Medium, 3, 0.30, 20.0, 0.0, false, false, false, false) > 0.0);
        assert!(d(Medium, 3, 0.27, 20.0, 0.0, false, false, false, true) > 0.0);
        assert!(d(Medium, 3, 0.24, 20.0, 0.0, false, false, false, true) > 0.0);
        assert_eq!(d(Medium, 3, 0.239, 20.0, 0.0, false, false, false, true), 0.0);
        // Stronger with revs, in lower gears and with the strength setting.
        assert!(
            d(Medium, 3, 1.0, 20.0, 0.0, false, false, false, false)
                > d(Medium, 3, 0.5, 20.0, 0.0, false, false, false, false)
        );
        assert!(
            d(Medium, 2, 0.8, 20.0, 0.0, false, false, false, false)
                > d(Medium, 6, 0.8, 20.0, 0.0, false, false, false, false)
        );
        assert!(
            d(Light, 3, 0.8, 20.0, 0.0, false, false, false, false) < on
                && on < d(Strong, 3, 0.9, 20.0, 0.0, false, false, false, false)
        );
        // Ramps in over JAKE_RAMP_MS.
        assert_eq!(compute_jake_decel(Strong, 2, 0.9, 20.0, 0.0, false, false, false, 0, false), 0.0);
        let half = compute_jake_decel(Strong, 2, 0.9, 20.0, 0.0, false, false, false, JAKE_RAMP_MS / 2, true);
        let full = compute_jake_decel(Strong, 2, 0.9, 20.0, 0.0, false, false, false, JAKE_RAMP_MS, true);
        assert!((half * 2.0 - full).abs() < 1e-4);
        assert_eq!(Strong.next(), Off);
        assert_eq!(JakeBrakeMode::parse("\"Strong\""), Some(Strong));
        assert_eq!(JakeBrakeMode::parse("off"), Some(Off));
        assert_eq!(JakeBrakeMode::parse("x"), None);
    }

    #[test]
    fn jake_brake_auto_per_car_and_purchase_state() {
        let mut st = State::new();
        assert_eq!(st.jake_policy, range::JAKE_POLICY_AUTO);
        assert_eq!(st.jake_strength, JakeBrakeMode::Medium);

        // Packer & Phantom have Jake Brake active by default under Auto (Per Car).
        for &truck in &[range::MODEL_PHANTOM, range::SPLITTER_TRUCK_MODELS[0]] {
            st.active_model = truck;
            st.active_plate = Some(String::from("TRK001"));
            st.active_car_key = range::car_store_key(truck, Some("TRK001"));
            st.active_default_jake = range::default_jake_fit(truck);
            st.refresh_active_jake_mode();
            assert!(st.active_fitted_jake());
            assert_eq!(st.jake_brake, JakeBrakeMode::Medium);
            assert_eq!(range::jake_upgrade_cost(st.active_fitted_jake()), None);
        }

        // Banshee does NOT have Jake Brake by default; buying it enables it for that plate only.
        let banshee = 0x4892_BE1F_9E76_DE37u64;
        st.active_model = banshee;
        st.active_plate = Some(String::from("PLATE1"));
        st.active_car_key = range::car_store_key(banshee, Some("PLATE1"));
        st.active_default_jake = range::default_jake_fit(banshee);
        st.refresh_active_jake_mode();
        assert!(!st.active_fitted_jake());
        assert_eq!(st.jake_brake, JakeBrakeMode::Off);
        assert_eq!(range::jake_upgrade_cost(st.active_fitted_jake()), Some(range::PRICE_JAKE_BRAKE));

        // Simulate purchase persisted for PLATE1.
        st.jake_cars.insert(st.active_car_key.clone(), true);
        st.jake_strength = st.jake_strength.next_strength(); // Medium -> Strong
        st.refresh_active_jake_mode();
        assert!(st.active_fitted_jake());
        assert_eq!(st.jake_brake, JakeBrakeMode::Strong);

        // Second Banshee (PLATE2) stays without Jake Brake.
        st.active_plate = Some(String::from("PLATE2"));
        st.active_car_key = range::car_store_key(banshee, Some("PLATE2"));
        st.refresh_active_jake_mode();
        assert!(!st.active_fitted_jake());
        assert_eq!(st.jake_brake, JakeBrakeMode::Off);

        // Switching back to PLATE1 restores purchased Strong Jake Brake; removing restores Off.
        st.active_plate = Some(String::from("PLATE1"));
        st.active_car_key = range::car_store_key(banshee, Some("PLATE1"));
        st.refresh_active_jake_mode();
        assert_eq!(st.jake_brake, JakeBrakeMode::Strong);
        st.jake_cars.remove(&st.active_car_key);
        st.refresh_active_jake_mode();
        assert_eq!(st.jake_brake, JakeBrakeMode::Off);
    }

    #[test]
    fn menu_groups_show_every_setting_once() {
        let all = [
            Item::Enabled, Item::ClutchMode, Item::AutoClutchArmed, Item::ShowHud, Item::SpeedUnits,
            Item::RevLimiter, Item::ShiftThrottleCut, Item::EngineBraking, Item::ClutchCreep,
            Item::LaunchBite, Item::StallEngine, Item::KbPreset, Item::CtrlPreset, Item::CtrlClutch,
            Item::ResetNeutral, Item::TransMode, Item::StartGear, Item::FreeRevPops, Item::RollCoal,
            Item::SmokeIntensity, Item::ProbeControls, Item::Status, Item::RangeSplit,
            Item::GearboxShop, Item::BuyRange, Item::BuySplitter, Item::BuyBoth, Item::BuyJakeBrake,
            Item::RemoveUpgrade, Item::RemoveJakeBrake,
            Item::RangeNoClutch, Item::RangePad, Item::SplitPad, Item::CyclePad, Item::JakeBrake,
            Item::JakeStrength, Item::JakeSound, Item::TrafficPatient, Item::TrafficPatience,
        ];
        let pages = [PAGE_MAIN, PAGE_GEARBOX, PAGE_SHOP, PAGE_CLUTCH, PAGE_CONTROLLER, PAGE_SOUND, PAGE_HUD, PAGE_TRAFFIC, PAGE_DEBUG];
        for item in all {
            let n: usize = pages.iter().map(|&p| page_items(p).iter().filter(|&&i| i == item).count()).sum();
            assert_eq!(n, 1, "{item:?} shown {n} times");
        }
        // The main page: the master switch, then one row per group, in order.
        assert_eq!(item_at(PAGE_MAIN, 0), Some(Item::Enabled));
        for (k, &(page, _)) in GROUPS.iter().enumerate() {
            assert_eq!(group_at(1 + k), Some(GROUPS[k]));
            assert!(!page_items(page).is_empty());
        }
        assert_eq!(group_at(0), None);
        assert_eq!(group_at(1 + GROUPS.len()), None);
    }

    #[test]
    fn v0415_feature_off_keeps_plain_gear_labels_and_settings_default_off() {
        let mut b = [0u8; 4];
        for (g, want) in [(-1, "R"), (0, "N"), (1, "1"), (6, "6"), (8, "8")] {
            // Off: the same text as before 0.4.15, whatever high / split were left at.
            assert_eq!(range::gear_label_into(&mut b, g, 0, true, true), want);
        }
        let st = State::new();
        assert_eq!(st.range_mode, 0);
        assert!(!st.range_no_clutch);
        assert_eq!(st.range_pad, range::PadButton::DpadLeft);
        assert_eq!(st.split_pad, range::PadButton::DpadRight);
        assert_eq!(st.hud_gear().1, "1");
        // Seeding lists the new keys for the launcher's Key Bindings tab.
        let seeded = seed_missing_keybindings_toml("").unwrap();
        assert!(seeded.contains("range = \"L\""), "{seeded}");
        assert!(seeded.contains("splitter = \"K\""), "{seeded}");
    }

    #[test]
    fn engine_load_tracks_demand() {
        // Hard pull in 2nd of 6: near full load, full smoke.
        let hard = engine_load(1.0, 0.8, 2, 6, 3.5);
        assert!(hard > 0.9, "{hard}");
        assert!(load_to_smoke(hard, 1.0) > 0.85);
        // Light cruise in 5th: low load, no smoke.
        let cruise = engine_load(0.25, 0.3, 5, 6, 0.1);
        assert!(cruise < LOAD_SMOKE_FLOOR, "{cruise}");
        assert_eq!(load_to_smoke(cruise, 1.0), 0.0);
        // Same pedal uphill (8 % grade) loads more than on the flat.
        let flat = engine_load(0.6, 0.5, 3, 6, 0.0);
        let hill = engine_load(0.6, 0.5, 3, 6, 9.81 * 0.08);
        assert!(hill > flat);
        assert!(load_to_smoke(hill, 1.0) > 0.0);
        // Lift-off: none.
        assert_eq!(engine_load(0.0, 0.9, 2, 6, 5.0), 0.0);
        // Reverse throttle counts by magnitude; NaN inputs are safe.
        assert!(engine_load(-1.0, 0.5, 1, 6, 2.0) > 0.5);
        assert_eq!(engine_load(f32::NAN, f32::NAN, 1, 6, f32::NAN), 0.0);
        // Intensity scales and clamps.
        assert!(load_to_smoke(0.5, 0.5) < load_to_smoke(0.5, 1.0));
        assert_eq!(load_to_smoke(1.0, 2.0), 1.0);
    }

    #[test]
    fn disengaged_always_outputs_zero_wheel_throttle() {
        // Neutral with full gas (throttle_in = 1.0): MUST output KEY_THROTTLE = 0.0
        // so GTA VI applies ZERO forward drive torque!
        let (t, b) = compute_neutral_channels(1.0, 0.0, false, 0, false);
        assert_eq!(t, Some(0.0));
        assert_eq!(b, Some(0.0));

        // Clutch held in 1st gear with full gas (throttle_in = 1.0): MUST output KEY_THROTTLE = 0.0!
        let (t, b) = compute_neutral_channels(1.0, 0.0, false, 1, true);
        assert_eq!(t, Some(0.0));
        assert_eq!(b, Some(0.0));

        // Releasing gas in Neutral: explicit throttle=0.0, brake=0.0 (coasts freely).
        let (t, b) = compute_neutral_channels(0.0, 0.0, false, 0, false);
        assert_eq!(t, Some(0.0));
        assert_eq!(b, Some(0.0));

        // Braking in Neutral / Clutch: throttle stays 0.0, brake passes through cleanly.
        let (t, b) = compute_neutral_channels(0.0, 0.85, false, 0, false);
        assert_eq!(t, Some(0.0));
        assert_eq!(b, Some(0.85));

        // Heel-toe (gas + brake while clutch held): wheel throttle MUST stay 0.0, brake passes through.
        let (t, b) = compute_neutral_channels(0.7, 0.75, false, 2, true);
        assert_eq!(t, Some(0.0));
        assert_eq!(b, Some(0.75));

        // Brief upshift cut: wheel throttle MUST be 0.0.
        let (t, b) = compute_neutral_channels(1.0, 0.0, true, 2, false);
        assert_eq!(t, Some(0.0));
        assert_eq!(b, None);
    }

    #[test]
    fn auto_selector_steps_with_park_lockout() {
        // Gate order P R N D 2 1, one notch per press in either direction.
        assert_eq!(AutoSel::P.step(1, 0.0), AutoSel::R);
        assert_eq!(AutoSel::R.step(1, 0.0), AutoSel::N);
        assert_eq!(AutoSel::N.step(1, 0.0), AutoSel::D);
        assert_eq!(AutoSel::D.step(1, 0.0), AutoSel::L2);
        assert_eq!(AutoSel::L2.step(1, 0.0), AutoSel::L1);
        assert_eq!(AutoSel::L1.step(1, 0.0), AutoSel::L1);
        assert_eq!(AutoSel::L1.step(-1, 20.0), AutoSel::L2);
        assert_eq!(AutoSel::L2.step(-1, 20.0), AutoSel::D);
        assert_eq!(AutoSel::D.step(-1, 0.0), AutoSel::N);
        assert_eq!(AutoSel::R.step(-1, 0.5), AutoSel::P);
        // Rolling: R stays R instead of dropping into P.
        assert_eq!(AutoSel::R.step(-1, 5.0), AutoSel::R);
        assert_eq!(AutoSel::D.range_top(6), Some(6));
        assert_eq!(AutoSel::L2.range_top(6), Some(2));
        assert_eq!(AutoSel::L1.range_top(6), Some(1));
        assert_eq!(AutoSel::N.range_top(6), None);
        assert_eq!(AutoSel::from_u8(AutoSel::L1 as u8), AutoSel::L1);
        assert_eq!(AutoSel::from_u8(AutoSel::D as u8), AutoSel::D);
        assert_eq!(AutoSel::L1.label(), "1");
    }

    #[test]
    fn auto_range_clamp_holds_selected_range() {
        // `1` on a box with R at 0, 1st at 1: everything clamps to 1st.
        assert_eq!(clamp_auto_range_gears(3, 4, 1, 1), (1, 1));
        // `2`: 3rd/4th come back to 2nd, 1st stays.
        assert_eq!(clamp_auto_range_gears(3, 4, 1, 2), (2, 2));
        assert_eq!(clamp_auto_range_gears(1, 2, 1, 2), (1, 2));
        // Out of range below (box left in R/N): into 1st.
        assert_eq!(clamp_auto_range_gears(0, 0, 1, 6), (1, 1));
        // `D`: untouched inside the range.
        assert_eq!(clamp_auto_range_gears(4, 5, 1, 6), (4, 5));
    }

    #[test]
    fn armed_clutch_gate_ignores_press_until_release() {
        let mut ignored = false;
        // Not armed, press: clutch counts.
        assert!(step_armed_clutch_gate(false, true, &mut ignored));
        // Armed mid-press: ignored from now on...
        assert!(!step_armed_clutch_gate(true, true, &mut ignored));
        // ...even after the weapon is put away while still held.
        assert!(!step_armed_clutch_gate(false, true, &mut ignored));
        // Release clears it; the next unarmed press counts again.
        assert!(step_armed_clutch_gate(false, false, &mut ignored));
        assert!(!ignored);
        assert!(step_armed_clutch_gate(false, true, &mut ignored));
        // Press that starts armed (RB = fire): never counts.
        let mut ignored = false;
        assert!(!step_armed_clutch_gate(true, true, &mut ignored));
        assert!(!step_armed_clutch_gate(false, true, &mut ignored));
    }

    #[test]
    fn armed_signal_has_grace_and_aim_intent() {
        assert!(armed_signal(true, 1000, 0, false));
        assert!(armed_signal(false, 1000, 1000 + ARMED_GRACE_MS, false));
        assert!(!armed_signal(false, 3000, 2500, false));
        assert!(armed_signal(false, 3000, 0, true));
        // Aim counts unless LB is the clutch or the shift-down button.
        assert!(aim_counts_as_armed(ControllerPreset::CircleSquare, ControllerClutch::RbR1));
        assert!(aim_counts_as_armed(ControllerPreset::DpadUpDown, ControllerClutch::RbR1));
        assert!(!aim_counts_as_armed(ControllerPreset::CircleSquare, ControllerClutch::LbL1));
        assert!(!aim_counts_as_armed(ControllerPreset::LbRb, ControllerClutch::Off));
    }

    #[test]
    fn v042_aim_held_on_any_source() {
        assert!(!aim_input_held(false, false, false, 0));
        assert!(aim_input_held(true, false, false, 0));
        assert!(aim_input_held(false, true, false, 0));
        assert!(aim_input_held(false, false, true, 0));
        assert!(aim_input_held(false, false, false, XINPUT_LB));
        assert!(!aim_input_held(false, false, false, XINPUT_RB));
    }

    #[test]
    fn v045_aim_grace_outlasts_the_l1_release() {
        let mut until = 0;
        assert!(!step_aim_grace(false, 1000, &mut until));
        assert!(step_aim_grace(true, 1000, &mut until));
        assert_eq!(until, 1000 + AIM_GRACE_MS);
        // R1 surfaces in the tick L1 is let go: still armed, so the press is ignored until release.
        assert!(step_aim_grace(false, 1016, &mut until));
        let mut ignored = false;
        assert!(!step_armed_clutch_gate(true, true, &mut ignored));
        assert!(!step_aim_grace(false, 1000 + AIM_GRACE_MS, &mut until));
        assert!(!step_armed_clutch_gate(false, true, &mut ignored), "held press stays ignored");
        assert!(step_armed_clutch_gate(false, false, &mut ignored));
        assert!(step_armed_clutch_gate(false, true, &mut ignored), "a new press after release counts");
    }

    #[test]
    fn v045_clutch_buttons_read_their_in_vehicle_actions() {
        let has = |c: ControllerClutch, k: Control| clutch_game_controls(c).iter().any(|x| x.hash() == k.hash());
        // R1 in a car is drive-by fire (`INPUT_VEH_ATTACK`); pad A is the handbrake.
        assert!(has(ControllerClutch::RbR1, CTRL_VEH_ATTACK));
        assert!(has(ControllerClutch::RbR1, CTRL_FRONTEND_RB));
        assert!(!has(ControllerClutch::RbR1, CTRL_VEH_HANDBRAKE));
        // The R1 clutch's own suppression list must not hide its source.
        for k in [CTRL_VEH_HANDBRAKE, CTRL_VEH_ATTACK2, CTRL_VEH_MELEE_RIGHT, CTRL_VEH_MELEE_HOLD] {
            assert!(!has(ControllerClutch::RbR1, k));
        }
        assert!(has(ControllerClutch::LbL1, CTRL_OPEN_TRUNK_MENU));
        assert!(clutch_game_controls(ControllerClutch::Off).is_empty());
        // v0.4.7: no clutch button reads the horn / nitrous action.
        for c in [ControllerClutch::LbL1, ControllerClutch::RbR1] {
            assert!(!has(c, CTRL_VEH_HORN));
        }
    }

    /// v0.4.7: a saved L3 clutch moves to R1 once; every other saved value is kept.
    #[test]
    fn v047_saved_l3_clutch_migrates_to_r1() {
        assert_eq!(migrate_ctrl_clutch(LEGACY_CTRL_CLUTCH_L3), (ControllerClutch::RbR1, true));
        assert_eq!(migrate_ctrl_clutch(0), (ControllerClutch::Off, false));
        assert_eq!(migrate_ctrl_clutch(1), (ControllerClutch::LbL1, false));
        assert_eq!(migrate_ctrl_clutch(2), (ControllerClutch::RbR1, false));
        assert_eq!(migrate_ctrl_clutch(9), (ControllerClutch::Off, false));
        // After the switch the saved value is R1, so the migration never fires twice.
        let (c, _) = migrate_ctrl_clutch(LEGACY_CTRL_CLUTCH_L3);
        assert_eq!(migrate_ctrl_clutch(c as i64), (ControllerClutch::RbR1, false));
    }

    #[test]
    fn v042_clutch_trace_line_names_every_flag() {
        let bits = clutch_trace_bits(&[true, false, true]);
        assert_eq!(bits, 0b101);
        let line = clutch_trace_line(bits);
        assert!(line.starts_with("pad=1 game=0 handbrake=1 veh_attack=0"));
        assert!(line.ends_with("key=0 shift=0 bound=0"));
        assert_eq!(line.split(' ').count(), CLUTCH_TRACE_NAMES.len());
    }

    #[test]
    fn v042_button_names_follow_controller() {
        assert_eq!(ControllerClutch::RbR1.label(true), "R1 (Hold)");
        assert_eq!(ControllerClutch::RbR1.label(false), "RB (Hold)");
        assert_eq!(ControllerPreset::CircleSquare.label(true), "Circle (Up) · Square (Down)");
        assert_eq!(ControllerPreset::LbRb.label(false), "LB / RB");
        assert_eq!(clutch_pad_bit(ControllerClutch::RbR1), XINPUT_RB);
        assert_eq!(clutch_pad_bit(ControllerClutch::Off), 0);
    }

    #[test]
    fn start_gear_neutral_unless_left_running_or_rolling() {
        let r = RememberedGear { gear: 3, sel: AutoSel::D, model: 42, at_ms: 0 };
        // Left running, same car, engine still on: keeps 3rd.
        assert_eq!(
            resolve_start_gear(Some(r), 42, true, 0.0, Some(1), false, StartGear::Neutral, false),
            (3, AutoSel::D)
        );
        // Engine off since (or a different model in that slot): Neutral.
        assert_eq!(
            resolve_start_gear(Some(r), 42, false, 0.0, Some(1), false, StartGear::Neutral, false),
            (0, AutoSel::N)
        );
        assert_eq!(
            resolve_start_gear(Some(r), 7, true, 0.0, Some(1), false, StartGear::Neutral, false),
            (0, AutoSel::N)
        );
        // Unstarted / after load: Neutral (manual) or Park (automatic).
        assert_eq!(
            resolve_start_gear(None, 42, false, 0.0, Some(1), false, StartGear::Neutral, false),
            (0, AutoSel::N)
        );
        assert_eq!(
            resolve_start_gear(None, 42, false, 0.0, Some(1), false, StartGear::Neutral, true),
            (0, AutoSel::P)
        );
        // Already rolling forward in 4th: matches the real gear.
        assert_eq!(
            resolve_start_gear(None, 42, true, 12.0, Some(4), false, StartGear::Neutral, false),
            (4, AutoSel::D)
        );
        // Rolling backward: R.
        assert_eq!(
            resolve_start_gear(None, 42, true, -3.0, None, true, StartGear::Neutral, false),
            (-1, AutoSel::R)
        );
        // Legacy behaviour on request.
        assert_eq!(
            resolve_start_gear(None, 42, true, 0.0, Some(1), false, StartGear::First, false),
            (1, AutoSel::D)
        );
    }

    #[test]
    fn armed_keeps_drive_by_controls_and_dpad_keeps_vehicle_menu() {
        let armed = SuppressCtx { armed: true, dpad_lr_held: false };
        assert!(!may_suppress(armed, CTRL_VEH_ATTACK));
        assert!(!may_suppress(armed, CTRL_VEH_AIM));
        assert!(!may_suppress(armed, CTRL_VEH_PASSENGER_ATTACK));
        assert!(may_suppress(armed, CTRL_VEH_CIN_CAM));
        let unarmed = SuppressCtx::default();
        assert!(may_suppress(unarmed, CTRL_VEH_ATTACK));
        let dpad = SuppressCtx { armed: false, dpad_lr_held: true };
        assert!(!may_suppress(dpad, CTRL_VEH_NEXT_RADIO));
        assert!(!may_suppress(dpad, CTRL_VEH_HEADLIGHT));
        assert!(may_suppress(dpad, CTRL_VEH_DUCK));
        assert_eq!(
            effective_controller_preset(ControllerPreset::LbRb, true),
            ControllerPreset::Off
        );
        assert_eq!(
            effective_controller_preset(ControllerPreset::CircleSquare, true),
            ControllerPreset::CircleSquare
        );
    }

    #[test]
    fn unloaded_flywheel_free_revs_bounces_and_decays_to_idle() {
        let idle = 95.0; // ~900 RPM
        let max = 750.0; // ~7160 RPM
        let mut omega = idle;
        let mut bounce_ms = 0u64;

        // 1. Full throttle rev-up from idle: climbs monotonically and reaches redline within ~0.35 s.
        for _ in 0..25 {
            let next = step_free_rev_omega(omega, idle, max, 1.0, 0.016, false, &mut bounce_ms, 16);
            assert!(next >= omega, "expected omega to climb: {omega} -> {next}");
            assert!(next <= max);
            omega = next;
        }
        assert!(omega >= max * 0.98, "expected quick rev-up to redline, got {omega}");

        // 2. Holding full throttle at redline with rev_limiter=true produces crisp bounce (dips & climbs).
        let mut saw_dip = false;
        let mut saw_climb = false;
        for _ in 0..20 {
            let next = step_free_rev_omega(omega, idle, max, 1.0, 0.016, true, &mut bounce_ms, 16);
            if next < omega - 0.5 {
                saw_dip = true;
            } else if next > omega + 0.5 {
                saw_climb = true;
            }
            assert!(next >= max * 0.93 && next <= max);
            omega = next;
        }
        assert!(saw_dip && saw_climb, "expected rev-limiter bounce at redline");

        // 3. Releasing throttle decays smoothly all the way back to idle within ~1.2 s.
        let mut prev = omega;
        for _ in 0..80 {
            let next = step_free_rev_omega(prev, idle, max, 0.0, 0.016, true, &mut bounce_ms, 16);
            assert!(next <= prev + 1e-4, "expected monotonic decay: {prev} -> {next}");
            assert!(next >= idle);
            prev = next;
        }
        assert!((prev - idle).abs() < 0.5, "expected smooth decay to idle ({idle}), got {prev}");
    }

    #[test]
    fn unloaded_flywheel_tracks_partial_throttle() {
        let idle = 95.0;
        let max = 750.0;
        let target_half = idle + 0.5 * (max - idle);
        let mut omega = idle;
        let mut bounce_ms = 0u64;

        for _ in 0..40 {
            omega = step_free_rev_omega(omega, idle, max, 0.5, 0.016, true, &mut bounce_ms, 16);
        }
        assert!(
            (omega - target_half).abs() < 1.0,
            "expected 50% throttle to settle at {target_half}, got {omega}"
        );
    }

    #[test]
    fn reverse_throttle_releases_brakes_completely() {
        let mut phase = 0u64;

        // Stopped in R + pressing W: full reverse throttle, ZERO brake (explicit 0.0).
        let (t, b) = compute_reverse_channels(1.0, 0.0, 0.0, true, 0.2, &mut phase, 16);
        assert_eq!(t, -1.0);
        assert_eq!(b, 0.0);

        // Moving backward in R + holding W: full reverse throttle, ZERO brake (no brake-fighting!).
        let (t, b) = compute_reverse_channels(0.8, 0.0, -6.5, true, 0.6, &mut phase, 16);
        assert_eq!(t, -0.8);
        assert_eq!(b, 0.0);

        // Coasting in R (both pedals released): zero throttle, zero brake.
        let (t, b) = compute_reverse_channels(0.0, 0.0, -5.0, true, 0.4, &mut phase, 16);
        assert_eq!(t, 0.0);
        assert_eq!(b, 0.0);
    }

    #[test]
    fn reverse_brake_stops_cleanly_without_fighting_throttle() {
        let mut phase = 0u64;

        // Moving backward in R + pressing S (brake): pure braking, zero throttle.
        let (t, b) = compute_reverse_channels(0.0, 1.0, -7.0, true, 0.5, &mut phase, 16);
        assert_eq!(t, 0.0);
        assert_eq!(b, 1.0);

        // Stopped in R + pressing S (brake): pure braking, never accelerates backward.
        let (t, b) = compute_reverse_channels(0.0, 0.9, 0.0, true, 0.15, &mut phase, 16);
        assert_eq!(t, 0.0);
        assert_eq!(b, 0.9);

        // Rolling forward in R + pressing W: smoothly brakes first before reversing.
        let (t, b) = compute_reverse_channels(0.75, 0.0, 4.0, true, 0.3, &mut phase, 16);
        assert_eq!(t, 0.0);
        assert_eq!(b, 0.75);
    }

    #[test]
    fn reverse_gear_burnouts_pass_both_reverse_throttle_and_brake() {
        let mut phase = 0u64;

        // Stopped in R + holding BOTH W (throttle) and S (brake): reverse burnout!
        let (t, b) = compute_reverse_channels(1.0, 1.0, 0.0, true, 0.4, &mut phase, 16);
        assert_eq!(t, -1.0);
        assert_eq!(b, 1.0);

        // Partial reverse burnout: both reverse throttle and brake pass through simultaneously.
        let (t, b) = compute_reverse_channels(0.85, 0.6, -0.5, true, 0.55, &mut phase, 16);
        assert_eq!(t, -0.85);
        assert_eq!(b, 0.6);

        // Verify synchronous VehicleControl_SetChannel detour passes both (-0.85, 0.6) cleanly
        // with at least CHANNEL_OVERRIDE_TTL_MS (50 ms) TTL.
        assert_eq!(
            resolve_set_channel_override(CTRL_OVERRIDE_FORCE, KEY_THROTTLE, 1.0, 0, 15, -0.85, 0.6),
            Some((-0.85, 1, CHANNEL_OVERRIDE_TTL_MS))
        );
        assert_eq!(
            resolve_set_channel_override(CTRL_OVERRIDE_FORCE, KEY_BRAKE, 0.0, 0, 15, -0.85, 0.6),
            Some((0.6, 1, CHANNEL_OVERRIDE_TTL_MS))
        );
    }

    #[test]
    fn reverse_rev_limiter_keeps_brake_zero() {
        let mut phase = 0u64;
        let mut saw_cut = false;
        let mut saw_drive = false;
        for _ in 0..10 {
            let (t, b) = compute_reverse_channels(1.0, 0.0, -12.0, true, 0.98, &mut phase, 16);
            assert_eq!(b, 0.0);
            if t == 0.0 {
                saw_cut = true;
            } else if t == -1.0 {
                saw_drive = true;
            }
        }
        assert!(saw_cut && saw_drive);
    }

    #[test]
    fn set_channel_detour_blocks_reverse_brake_fighting_and_disengaged_throttle() {
        // Reverse: GTA VI tries to write KEY_BRAKE=1.0 (arcade "W while reversing = hit brakes")
        // and KEY_THROTTLE=+1.0. Our detour replaces them synchronously with (0.0, -1.0) and
        // guarantees TTL is at least CHANNEL_OVERRIDE_TTL_MS (50 ms) and capped at 120 ms.
        let brk = resolve_set_channel_override(CTRL_OVERRIDE_FORCE, KEY_BRAKE, 1.0, 0, 200, -1.0, 0.0);
        assert_eq!(brk, Some((0.0, 1, 120)));

        let thr = resolve_set_channel_override(CTRL_OVERRIDE_FORCE, KEY_THROTTLE, 1.0, 0, 15, -1.0, 0.0);
        assert_eq!(thr, Some((-1.0, 1, CHANNEL_OVERRIDE_TTL_MS)));

        // Unrelated channels (e.g. steering) pass straight through untouched.
        const KEY_STEER: u64 = 0x74D5_E091_0000_0000;
        assert_eq!(
            resolve_set_channel_override(CTRL_OVERRIDE_FORCE, KEY_STEER, 0.5, 0, 15, -1.0, 0.0),
            None
        );

        // Neutral / Clutch held while pressing W: GTA VI writes KEY_THROTTLE=1.0 -> ALWAYS forced to 0.0!
        let neut = resolve_set_channel_override(CTRL_OVERRIDE_FORCE, KEY_THROTTLE, 1.0, 1, 50, 0.0, 0.0);
        assert_eq!(neut, Some((0.0, 1, CHANNEL_OVERRIDE_TTL_MS)));

        // Neutral / Clutch held while pressing brake: KEY_BRAKE passes desired brake value cleanly.
        let neut_brk = resolve_set_channel_override(CTRL_OVERRIDE_FORCE, KEY_BRAKE, 0.9, 0, 15, 0.0, 0.9);
        assert_eq!(neut_brk, Some((0.9, 1, CHANNEL_OVERRIDE_TTL_MS)));

        // THROTTLE_ONLY (rev limiter / stall / upshift cut): cuts throttle, passes brake through.
        assert_eq!(
            resolve_set_channel_override(CTRL_OVERRIDE_THROTTLE_ONLY, KEY_THROTTLE, 1.0, 0, 15, 0.0, 0.0),
            Some((0.0, 1, CHANNEL_OVERRIDE_TTL_MS))
        );
        assert_eq!(
            resolve_set_channel_override(CTRL_OVERRIDE_THROTTLE_ONLY, KEY_BRAKE, 0.8, 0, 15, 0.0, 0.0),
            None
        );

        // OFF (normal forward driving): passes everything through untouched.
        assert_eq!(
            resolve_set_channel_override(CTRL_OVERRIDE_OFF, KEY_THROTTLE, 0.9, 0, 15, 0.0, 0.0),
            None
        );
    }

    #[test]
    fn manual_clutch_hold_and_shift_never_double_shift() {
        // Manual Clutch mode: holding Shift disengages clutch immediately; releasing re-engages.
        assert!(is_clutch_engaged_state(ClutchMode::Manual, 1000, 0, true, false, false));
        assert!(!is_clutch_engaged_state(ClutchMode::Manual, 1000, 0, false, false, false));

        // Bound custom clutch key works as true hold-to-clutch in BOTH Manual and Auto modes.
        assert!(is_clutch_engaged_state(ClutchMode::Manual, 1000, 0, false, true, false));
        assert!(is_clutch_engaged_state(ClutchMode::Auto, 1000, 0, false, true, false));

        // Controller hold-to-clutch (e.g. LB/L1) works in BOTH Manual and Auto modes.
        assert!(is_clutch_engaged_state(ClutchMode::Manual, 1000, 0, false, false, true));
        assert!(is_clutch_engaged_state(ClutchMode::Auto, 1000, 0, false, false, true));

        // Shift alone does NOT disengage clutch in Auto Clutch mode.
        assert!(!is_clutch_engaged_state(ClutchMode::Auto, 1000, 0, true, false, false));

        // Tap-to-clutch latch expires cleanly after CLUTCH_LATCH_MS.
        assert!(is_clutch_engaged_state(ClutchMode::Manual, 1100, 1250, false, false, false));
        assert!(!is_clutch_engaged_state(ClutchMode::Manual, 1250, 1250, false, false, false));

        // Default `[PageUp, Shift+PageUp]` already has a Shift chord -> shift_bypass_keys MUST be empty
        // so `Shift+PageUp` can NEVER fire both `m.action` and `shift_bypass`!
        let default_up = [Chord::new(Key::PageUp), Chord::new(Key::PageUp).shift()];
        assert!(extract_shift_bypass_keys(&default_up).is_empty());

        // Custom plain rebind `[Key::E]` has no Shift+E chord -> included in shift_bypass_keys.
        let custom_rebind = [Chord::new(Key::E)];
        assert_eq!(extract_shift_bypass_keys(&custom_rebind), vec![Key::E]);

        // Snappy SHIFT_DEBOUNCE_MS = 45 blocks same-frame/bounce double shifts while allowing
        // rapid multi-gear downshifting & quick upshifting.
        assert_eq!(SHIFT_DEBOUNCE_MS, 45);
        assert!(can_shift_now(1000, 0));
        assert!(!can_shift_now(1000, 1000));
        assert!(!can_shift_now(1044, 1000));
        assert!(can_shift_now(1045, 1000));

        // Even if shift_bypass is active for a custom key, it NEVER fires if `m.action` already
        // shifted on this tick OR within SHIFT_DEBOUNCE_MS.
        assert!(!should_trigger_shift_bypass(true, true, false, true, 1000, 0));
        assert!(should_trigger_shift_bypass(true, true, false, false, 1000, 0));
        assert!(!should_trigger_shift_bypass(true, true, true, false, 1016, 0)); // held, not rising edge
        assert!(!should_trigger_shift_bypass(false, true, false, false, 1200, 0)); // Shift not held
        assert!(!should_trigger_shift_bypass(true, true, false, false, 1030, 1000)); // within 45ms debounce
        assert!(should_trigger_shift_bypass(true, true, false, false, 1045, 1000)); // after 45ms debounce
    }

    #[test]
    fn forward_gear_allows_burnouts_while_blocking_stop_auto_reverse() {
        let mut phase = 0u64;

        // Stopped in 1st gear + holding BOTH brake and throttle -> Burnout (passes BOTH channels!).
        let plan = compute_forward_channel_plan(1.0, 1.0, 0.0, true, 0.4, &mut phase, 16);
        assert_eq!(
            plan,
            ForwardChannelPlan::Burnout {
                throttle: 1.0,
                brake: 1.0,
            }
        );
        // Verify synchronous detour passes both throttle & brake through for burnout.
        assert_eq!(
            resolve_set_channel_override(CTRL_OVERRIDE_FORCE, KEY_THROTTLE, 0.0, 0, 15, 1.0, 1.0),
            Some((1.0, 1, CHANNEL_OVERRIDE_TTL_MS))
        );
        assert_eq!(
            resolve_set_channel_override(CTRL_OVERRIDE_FORCE, KEY_BRAKE, 0.0, 0, 15, 1.0, 1.0),
            Some((1.0, 1, CHANNEL_OVERRIDE_TTL_MS))
        );

        // Partial brake + throttle while barely rolling -> still Burnout!
        let plan = compute_forward_channel_plan(0.8, 0.5, 0.2, true, 0.7, &mut phase, 16);
        assert_eq!(
            plan,
            ForwardChannelPlan::Burnout {
                throttle: 0.8,
                brake: 0.5,
            }
        );

        // Stopped in 1st gear + brake ONLY (no throttle) -> PreventAutoReverse (throttle = 0.0).
        let plan = compute_forward_channel_plan(0.0, 0.9, 0.0, true, 0.15, &mut phase, 16);
        assert_eq!(plan, ForwardChannelPlan::PreventAutoReverse { brake: 0.9 });

        // Normal forward driving at speed -> PassThrough.
        let plan = compute_forward_channel_plan(0.85, 0.0, 12.0, true, 0.65, &mut phase, 16);
        assert_eq!(plan, ForwardChannelPlan::PassThrough);
    }

    #[test]
    fn disengaged_omega_bounds_isolate_free_rev_during_coasting() {
        // Prefers live `CTransmission::Update` per-vehicle bounds when valid.
        let bounds = resolve_engine_omega_bounds(95.0, 750.0, 90.0, 700.0);
        assert_eq!(bounds, Some((90.0, 700.0)));

        // Falls back cleanly to CEngine bounds when CTransmission bounds are 0 or NaN.
        let bounds = resolve_engine_omega_bounds(95.0, 750.0, 0.0, 0.0);
        assert_eq!(bounds, Some((95.0, 750.0)));
        let bounds = resolve_engine_omega_bounds(0.0, 720.0, 88.0, 0.0);
        assert_eq!(bounds, Some((88.0, 720.0)));
        let bounds = resolve_engine_omega_bounds(f32::NAN, f32::NAN, 85.0, 680.0);
        assert_eq!(bounds, Some((85.0, 680.0)));

        // Rejects invalid/degenerate max omega.
        assert_eq!(resolve_engine_omega_bounds(95.0, 5.0, 90.0, 5.0), None);
    }

    #[test]
    fn controller_circle_square_lb_clutch_and_keyboard_presets() {
        // Circle/Square preset cycles right after Off.
        assert_eq!(ControllerPreset::Off.next(), ControllerPreset::CircleSquare);
        assert_eq!(ControllerPreset::from_i64(3), ControllerPreset::CircleSquare);

        // Short taps on Circle/Square or conflicting keyboard keys continuously suppress melee /
        // camera / weapon actions (even while idle so frame 0 never slips through), releasing ONLY
        // after a sustained hold >= 300 ms.
        assert!(should_suppress_hold_conflict(false, 0, 1000));
        assert!(should_suppress_hold_conflict(true, 1000, 1000));
        assert!(should_suppress_hold_conflict(true, 1000, 1299));
        assert!(!should_suppress_hold_conflict(true, 1000, 1300));
        assert!(!should_suppress_hold_conflict(true, 1000, 1500));

        // Gameplay shift keys (R/F/Q/E/X/Tab/etc.) trigger melee conflict suppression; dedicated
        // shift keys (PageUp/PageDown/Numpad+/-) and WASD do not.
        assert!(key_conflicts_with_in_car_melee(Key::R));
        assert!(key_conflicts_with_in_car_melee(Key::F));
        assert!(key_conflicts_with_in_car_melee(Key::Q));
        assert!(key_conflicts_with_in_car_melee(Key::E));
        assert!(key_conflicts_with_in_car_melee(Key::X));
        assert!(!key_conflicts_with_in_car_melee(Key::PageUp));
        assert!(!key_conflicts_with_in_car_melee(Key::PageDown));
        assert!(!key_conflicts_with_in_car_melee(Key::NumpadAdd));
        assert!(!key_conflicts_with_in_car_melee(Key::W));

        // Controller clutch cycles Off -> LB/L1 -> RB/R1 -> Off (v0.4.7: L3 removed).
        assert_eq!(ControllerClutch::Off.next(), ControllerClutch::LbL1);
        assert_eq!(ControllerClutch::LbL1.next(), ControllerClutch::RbR1);
        assert_eq!(ControllerClutch::RbR1.next(), ControllerClutch::Off);
        for ps in [true, false] {
            let mut c = ControllerClutch::Off;
            for _ in 0..3 {
                assert!(!c.label(ps).contains("L3") && !c.label(ps).contains("LS"));
                c = c.next();
            }
        }

        // In-game Keyboard Presets map cleanly.
        assert_eq!(KeyboardPreset::Default.shift_keys(), None);
        assert_eq!(KeyboardPreset::QE.shift_keys(), Some((Key::E, Key::Q)));
        assert_eq!(KeyboardPreset::RF.shift_keys(), Some((Key::R, Key::F)));
        assert_eq!(
            KeyboardPreset::NumPlusMinus.shift_keys(),
            Some((Key::NumpadAdd, Key::NumpadSubtract))
        );

        // XInput hardware bits & GTA VI control fallbacks resolve all 3 controller presets.
        assert_eq!(
            resolve_controller_shift_inputs(ControllerPreset::Off, XINPUT_B | XINPUT_X, true, true),
            (false, false)
        );
        assert_eq!(
            resolve_controller_shift_inputs(ControllerPreset::CircleSquare, XINPUT_B, false, false),
            (true, false)
        );
        assert_eq!(
            resolve_controller_shift_inputs(ControllerPreset::CircleSquare, XINPUT_X, false, false),
            (false, true)
        );
        assert_eq!(
            resolve_controller_shift_inputs(ControllerPreset::LbRb, XINPUT_RB, false, false),
            (true, false)
        );
        assert_eq!(
            resolve_controller_shift_inputs(ControllerPreset::LbRb, XINPUT_LB, false, false),
            (false, true)
        );
        assert_eq!(
            resolve_controller_shift_inputs(ControllerPreset::DpadUpDown, XINPUT_DPAD_UP, false, false),
            (true, false)
        );
        assert_eq!(
            resolve_controller_shift_inputs(ControllerPreset::DpadUpDown, XINPUT_DPAD_DOWN, false, false),
            (false, true)
        );
        // Native DualSense/GameInput fallback (xinput == 0, game control active).
        assert_eq!(
            resolve_controller_shift_inputs(ControllerPreset::CircleSquare, 0, true, false),
            (true, false)
        );

        // Controller clutch mapping for LB/L1, RB/R1 via XInput & game fallback.
        assert!(!resolve_controller_clutch_input(ControllerClutch::Off, XINPUT_LB, true));
        assert!(resolve_controller_clutch_input(ControllerClutch::LbL1, XINPUT_LB, false));
        assert!(resolve_controller_clutch_input(ControllerClutch::RbR1, XINPUT_RB, false));
        assert!(!resolve_controller_clutch_input(ControllerClutch::RbR1, 0x0040, false)); // L3 bit
        assert!(resolve_controller_clutch_input(ControllerClutch::LbL1, 0, true));
    }

    #[test]
    fn disengaged_throttle_suppression_preserves_free_rev_and_natural_coasting() {
        // When `INPUT_VEH_ACCELERATE` is disabled (ctrl_throttle == 0.0), W or XInput RT still
        // drives our unloaded flywheel free-revving smoothly!
        assert_eq!(resolve_free_rev_throttle(0.0, true, 0.0), 1.0);
        assert_eq!(resolve_free_rev_throttle(0.0, false, 0.65), 0.65);
        assert_eq!(resolve_free_rev_throttle(0.4, false, 0.0), 0.4);
        assert_eq!(resolve_free_rev_throttle(0.0, false, 0.0), 0.0);

        // Rolling at 20 m/s on flat ground in Neutral/Clutch: if GTA VI maintains constant speed
        // (prev == 20.0, cur == 20.0), coast-down enforces natural rolling + aero deceleration!
        let decel = compute_disengaged_coast_decel(20.0, 0.0, 0.0, false, Some(20.0), 0.016);
        assert!(decel > 0.015 && decel < 0.04, "expected natural coast decel, got {decel}");

        // Multi-tick simulation on flat ground: even if GTA VI leaks +0.025 m/s phantom torque
        // EVERY tick while holding 100% throttle in Neutral/Clutch, speed decays monotonically
        // (~1.6 m/s per second at 20 m/s) instead of maintaining coasting speed!
        let mut speed = 20.0f32;
        let mut prev = Some(speed);
        for _ in 0..62 {
            // Simulate GTA VI leaking +0.025 m/s (+1.56 m/s²) phantom forward creep.
            let leaked = speed + 0.025;
            let drop = compute_disengaged_coast_decel(leaked, 0.0, 0.0, false, prev, 0.016);
            speed = leaked - drop;
            prev = Some(speed);
        }
        assert!(
            speed < 18.6 && speed > 17.8,
            "expected clean ~1.6 m/s coast-down over 1s despite leaked torque, got {speed}"
        );

        // If the car already decelerated naturally by more than the rolling-resistance floor,
        // coast guard adds ZERO extra drag.
        let no_extra = compute_disengaged_coast_decel(19.95, 0.0, 0.0, false, Some(20.0), 0.016);
        assert_eq!(no_extra, 0.0);

        // Braking, handbrake, truly stopped (< 0.01 m/s), or rolling downhill (forward with
        // fwd_z < -0.02, OR reverse with fwd_z > 0.02): ZERO extra drag.
        assert_eq!(compute_disengaged_coast_decel(20.0, 0.0, 0.5, false, Some(20.0), 0.016), 0.0);
        assert_eq!(compute_disengaged_coast_decel(20.0, 0.0, 0.0, true, Some(20.0), 0.016), 0.0);
        assert_eq!(compute_disengaged_coast_decel(0.005, 0.0, 0.0, false, Some(0.005), 0.016), 0.0);
        assert_eq!(compute_disengaged_coast_decel(20.0, -0.08, 0.0, false, Some(20.0), 0.016), 0.0);
        assert_eq!(compute_disengaged_coast_decel(-10.0, 0.08, 0.0, false, Some(-10.0), 0.016), 0.0);

        // Sudden rear-end collision (+5 m/s in one tick) is NOT cancelled out.
        let bump_decel = compute_disengaged_coast_decel(15.0, 0.0, 0.0, false, Some(10.0), 0.016);
        assert!(bump_decel < 0.05, "expected collision impulse preserved, got {bump_decel}");
    }

    #[test]
    fn uphill_disengaged_coasting_decelerates_under_gravity_and_never_climbs_incline() {
        // 1. Moving uphill on a ~12% incline (travel_z = +0.12 -> gravity = 1.18 m/s²) with
        //    100% throttle held and GTA VI leaking +0.03 m/s (+1.88 m/s²) torque every tick:
        //    speed MUST decelerate strongly under `rolling_drag + 9.81 * travel_z` (~2.8 m/s²),
        //    NEVER climb or hold speed!
        let mut speed = 15.0f32;
        let mut prev = Some(speed);
        for _ in 0..62 {
            let leaked = speed + 0.03;
            let drop = compute_disengaged_coast_decel(leaked, 0.12, 0.0, false, prev, 0.016);
            speed = leaked - drop;
            prev = Some(speed);
        }
        assert!(
            speed < 12.6 && speed > 11.5,
            "expected strong uphill gravity + drag decel (~2.6 m/s over 1s), got {speed}"
        );

        // 2. Stopped on an incline (0.0 m/s, fwd_z = +0.15) with leaked torque trying to push
        //    the car uphill (+0.05 m/s per tick): MUST cancel to 0.0 every tick (ZERO climb!).
        let mut stopped = 0.0f32;
        let mut prev_stop = Some(0.0f32);
        for _ in 0..30 {
            let leaked = stopped + 0.05;
            let drop = compute_disengaged_coast_decel(leaked, 0.15, 0.0, false, prev_stop, 0.016);
            stopped = leaked - drop;
            prev_stop = Some(stopped);
            assert!(
                stopped <= 0.001,
                "car must never creep uphill from a stop in Neutral/Clutch, got {stopped}"
            );
        }

        // 3. Once rolling backward downhill (fwd_speed < 0 on fwd_z = +0.15 -> travel_z = -0.15),
        //    natural downhill gravity roll is preserved (decel == 0.0).
        assert_eq!(
            compute_disengaged_coast_decel(-3.0, 0.15, 0.0, false, Some(-2.5), 0.016),
            0.0
        );
    }

    #[test]
    fn controller_shift_fires_on_frame_zero_while_suppressing_conflicts_until_300ms() {
        let mut prev_down = false;
        let mut down_since = 0u64;
        let mut last_shift = 0u64;

        // Idle (t = 1000): no shift, conflicts continuously suppressed so frame 0 can never leak.
        let (shift, suppress) =
            step_controller_shift_button(false, &mut prev_down, &mut down_since, 1000, false, last_shift);
        assert!(!shift);
        assert!(suppress);

        // Frame 0 of tap (t = 1016, elapsed == 0 ms): shift fires INSTANTLY while headlights/melee
        // remain suppressed!
        let (shift, suppress) =
            step_controller_shift_button(true, &mut prev_down, &mut down_since, 1016, false, last_shift);
        assert!(shift, "shift MUST fire on frame 0 (0 ms delay)!");
        assert!(suppress, "conflicting headlight/melee actions MUST stay suppressed on frame 0!");
        last_shift = 1016;

        // Mid-tap at 80 ms (t = 1096): no double shift, conflicts still suppressed.
        let (shift, suppress) =
            step_controller_shift_button(true, &mut prev_down, &mut down_since, 1096, false, last_shift);
        assert!(!shift);
        assert!(suppress);

        // Release tap at 112 ms (t = 1128): conflicts remain suppressed, down_since resets.
        let (shift, suppress) =
            step_controller_shift_button(false, &mut prev_down, &mut down_since, 1128, false, last_shift);
        assert!(!shift);
        assert!(suppress);
        assert_eq!(down_since, 0);

        // Sustained hold test: press at t = 2000 -> shifts instantly on frame 0, suppresses at
        // 299 ms (t = 2299), and releases conflicting game action at 300 ms (t = 2300)!
        let (shift, suppress) =
            step_controller_shift_button(true, &mut prev_down, &mut down_since, 2000, false, last_shift);
        assert!(shift);
        assert!(suppress);
        let (shift, suppress) =
            step_controller_shift_button(true, &mut prev_down, &mut down_since, 2299, false, 2000);
        assert!(!shift);
        assert!(suppress, "conflicts must stay suppressed at 299 ms");
        let (shift, suppress) =
            step_controller_shift_button(true, &mut prev_down, &mut down_since, 2300, false, 2000);
        assert!(!shift);
        assert!(!suppress, "held game action must pass through at >= 300 ms");
    }

    #[test]
    fn launcher_keybindings_toml_seeding_preserves_menu_and_custom_keys() {
        // Fresh launcher-created TOML with only `menu = "F6"` -> seeds all 4 actions!
        let seeded = seed_missing_keybindings_toml("[keys]\nmenu = \"F6\"\n")
            .expect("expected missing manual-transmission keys to be seeded");
        let (cfg, _) = Config::parse(&seeded);
        assert_eq!(cfg.get("keys.menu"), Some("F6"));
        assert_eq!(cfg.get("keys.shift_up"), Some(DEFAULT_KEY_SHIFT_UP));
        assert_eq!(cfg.get("keys.shift_down"), Some(DEFAULT_KEY_SHIFT_DOWN));
        assert_eq!(cfg.get("keys.clutch"), Some(DEFAULT_KEY_CLUTCH));
        assert_eq!(cfg.get("keys.neutral"), Some(DEFAULT_KEY_NEUTRAL));

        // Running again on the seeded TOML is a no-op (`None`).
        assert!(seed_missing_keybindings_toml(&seeded).is_none());

        // User-customized `shift_up = "E"` is NEVER overwritten; only missing keys are added.
        let partial = "[keys]\nmenu = \"F8\"\nshift_up = \"E\"\n";
        let updated = seed_missing_keybindings_toml(partial)
            .expect("expected missing shift_down/clutch/neutral to be seeded");
        let (cfg2, _) = Config::parse(&updated);
        assert_eq!(cfg2.get("keys.menu"), Some("F8"));
        assert_eq!(cfg2.get("keys.shift_up"), Some("E"));
        assert_eq!(cfg2.get("keys.shift_down"), Some(DEFAULT_KEY_SHIFT_DOWN));
        assert_eq!(cfg2.get("keys.clutch"), Some(DEFAULT_KEY_CLUTCH));
        assert_eq!(cfg2.get("keys.neutral"), Some(DEFAULT_KEY_NEUTRAL));
    }

    #[test]
    fn set_channel_zero_ttl_never_expires_early_and_long_tick_coast_guard_cancels_over_10kmh_torque() {
        // Native GTA VI per-frame `VehicleControl_SetChannel` calls can pass `orig_ttl_ms = 0`.
        // Previously `0.clamp(1, 30)` produced a 1 ms TTL that expired before the next physics step!
        // Now it ALWAYS holds for at least `CHANNEL_OVERRIDE_TTL_MS` (50 ms).
        assert_eq!(
            resolve_set_channel_override(CTRL_OVERRIDE_FORCE, KEY_THROTTLE, 1.0, 0, 0, 0.0, 0.0),
            Some((0.0, 1, CHANNEL_OVERRIDE_TTL_MS))
        );
        assert_eq!(
            resolve_set_channel_override(CTRL_OVERRIDE_THROTTLE_ONLY, KEY_THROTTLE, 1.0, 0, 0, 0.0, 0.0),
            Some((0.0, 1, CHANNEL_OVERRIDE_TTL_MS))
        );

        // Over 10 km/h (e.g. 15 m/s = 54 km/h) across a ~250 ms home-thread tick (`coast_dt = 0.25`):
        // even if GTA VI leaked +2.6 m/s of forward torque across those 250 ms (which previously
        // tripped the hardcoded `delta < -2.5` collision guard and went uncanceled!), the dt-scaled
        // collision threshold (`15.0 * 0.25 = 3.75 m/s`) cancels ALL leaked torque + applies full
        // 250 ms natural rolling/aero coast-down!
        let prev = 15.0f32;
        let leaked = prev + 2.6;
        let decel = compute_disengaged_coast_decel(leaked, 0.0, 0.0, false, Some(prev), 0.25);
        let after = leaked - decel;
        assert!(
            after < prev - 0.3 && after > prev - 0.5,
            "expected 250ms coast-down to cancel +2.6 m/s leaked torque and slow below {prev}, got {after}"
        );

        // True sudden collision impulse (+6.0 m/s in 250 ms > 3.75 m/s) is still preserved.
        let collision_decel =
            compute_disengaged_coast_decel(prev + 6.0, 0.0, 0.0, false, Some(prev), 0.25);
        assert!(
            collision_decel < 0.6,
            "expected sudden +6 m/s collision impulse preserved, got decel={collision_decel}"
        );
    }

    #[test]
    fn controller_shift_60hz_catches_short_taps_and_rapid_double_tap() {
        let mut prev_down = false;
        let mut down_since = 0u64;
        let mut last_shift = 0u64;

        // Short 64 ms tap (4 frames at 60 Hz) — a 250 ms home-thread tick would miss this
        // completely, while 60 Hz physics-thread polling catches it on frame 0 and keeps
        // headlights/melee continuously suppressed on every single frame!
        let mut shifts = 0;
        for (i, &down) in [false, true, true, true, true, false, false].iter().enumerate() {
            let t = 1000 + (i as u64) * 16;
            let (edge, suppress) = step_controller_shift_button(
                down,
                &mut prev_down,
                &mut down_since,
                t,
                false,
                last_shift,
            );
            assert!(suppress, "conflicts must stay suppressed throughout short 64 ms tap (t={t})");
            if edge {
                shifts += 1;
                last_shift = t;
            }
        }
        assert_eq!(shifts, 1, "short 64 ms tap must trigger exactly 1 shift on frame 0");

        // Second quick tap 80 ms later (>= 45 ms debounce) fires immediately too.
        let (edge2, suppress2) = step_controller_shift_button(
            true,
            &mut prev_down,
            &mut down_since,
            1160,
            false,
            last_shift,
        );
        assert!(edge2, "rapid second tap must fire immediately");
        assert!(suppress2, "conflicts must stay suppressed on second tap");
    }

    #[test]
    fn high_rpm_downshift_engine_braking_scales_with_rpm_gear_and_mode() {
        let idle = 900.0;
        let redline = 7200.0;
        let dt = 0.016;

        // 1. Scales strongly with RPM (high RPM >> mid RPM >> near-idle).
        let hi_rpm = compute_engine_braking_decel(
            EngineBrakingMode::Normal, 2, 6800.0, idle, redline, 25.0, 0.0, 0.0, false, false, 0.0, dt,
        );
        let mid_rpm = compute_engine_braking_decel(
            EngineBrakingMode::Normal, 2, 3800.0, idle, redline, 25.0, 0.0, 0.0, false, false, 0.0, dt,
        );
        let low_rpm = compute_engine_braking_decel(
            EngineBrakingMode::Normal, 2, 1300.0, idle, redline, 25.0, 0.0, 0.0, false, false, 0.0, dt,
        );
        assert!(hi_rpm > mid_rpm * 2.0, "high RPM ({hi_rpm}) should brake much harder than mid ({mid_rpm})");
        assert!(mid_rpm > low_rpm, "mid RPM ({mid_rpm}) should brake harder than low ({low_rpm})");
        assert_eq!(low_rpm, 0.0, "near-idle RPM should produce zero engine braking");

        // 2. Lower gears brake much harder than 5th/6th.
        let g1 = compute_engine_braking_decel(
            EngineBrakingMode::Normal, 1, 6500.0, idle, redline, 15.0, 0.0, 0.0, false, false, 0.0, dt,
        );
        let g2 = compute_engine_braking_decel(
            EngineBrakingMode::Normal, 2, 6500.0, idle, redline, 22.0, 0.0, 0.0, false, false, 0.0, dt,
        );
        let g3 = compute_engine_braking_decel(
            EngineBrakingMode::Normal, 3, 6500.0, idle, redline, 30.0, 0.0, 0.0, false, false, 0.0, dt,
        );
        let g5 = compute_engine_braking_decel(
            EngineBrakingMode::Normal, 5, 6500.0, idle, redline, 45.0, 0.0, 0.0, false, false, 0.0, dt,
        );
        let g6 = compute_engine_braking_decel(
            EngineBrakingMode::Normal, 6, 6500.0, idle, redline, 55.0, 0.0, 0.0, false, false, 0.0, dt,
        );
        assert!(g1 > g2 && g2 > g3 && g3 > g5 && g5 > g6);

        // 3. Downshift compression surge boosts high-RPM braking and respects Normal (3.2 m/s²)
        //    and Strong (5.0 m/s²) caps.
        let norm_steady = compute_engine_braking_decel(
            EngineBrakingMode::Normal, 1, 7200.0, idle, redline, 18.0, 0.0, 0.0, false, false, 0.0, 1.0,
        );
        let norm_surge = compute_engine_braking_decel(
            EngineBrakingMode::Normal, 1, 7200.0, idle, redline, 18.0, 0.0, 0.0, false, false, 1.0, 1.0,
        );
        let strong_surge = compute_engine_braking_decel(
            EngineBrakingMode::Strong, 1, 7200.0, idle, redline, 25.0, 0.0, 0.0, false, false, 1.0, 1.0,
        );
        assert!(norm_surge > norm_steady, "downshift surge should boost braking");
        assert!((norm_surge - 3.2).abs() < 0.05, "Normal peak should cap at ~3.2 m/s², got {norm_surge}");
        assert!((strong_surge - 5.0).abs() < 0.05, "Strong peak should cap at ~5.0 m/s², got {strong_surge}");

        // 4. Inactive on Off, throttle, brake, handbrake, airborne, Neutral/Reverse, or <= 2.0 m/s.
        assert_eq!(compute_engine_braking_decel(EngineBrakingMode::Off, 1, 7000.0, idle, redline, 15.0, 0.0, 0.0, false, false, 1.0, dt), 0.0);
        assert_eq!(compute_engine_braking_decel(EngineBrakingMode::Normal, 1, 7000.0, idle, redline, 15.0, 0.10, 0.0, false, false, 1.0, dt), 0.0);
        assert_eq!(compute_engine_braking_decel(EngineBrakingMode::Normal, 1, 7000.0, idle, redline, 15.0, 0.0, 0.10, false, false, 1.0, dt), 0.0);
        assert_eq!(compute_engine_braking_decel(EngineBrakingMode::Normal, 1, 7000.0, idle, redline, 15.0, 0.0, 0.0, true, false, 1.0, dt), 0.0);
        assert_eq!(compute_engine_braking_decel(EngineBrakingMode::Normal, 1, 7000.0, idle, redline, 15.0, 0.0, 0.0, false, true, 1.0, dt), 0.0);
        assert_eq!(compute_engine_braking_decel(EngineBrakingMode::Normal, 0, 7000.0, idle, redline, 15.0, 0.0, 0.0, false, false, 1.0, dt), 0.0);
        assert_eq!(compute_engine_braking_decel(EngineBrakingMode::Normal, -1, 7000.0, idle, redline, 15.0, 0.0, 0.0, false, false, 1.0, dt), 0.0);
        assert_eq!(compute_engine_braking_decel(EngineBrakingMode::Normal, 1, 7000.0, idle, redline, 2.0, 0.0, 0.0, false, false, 1.0, dt), 0.0);

        // 5. Never drops speed below ENGINE_BRAKE_MIN_SPEED (2.0 m/s) or reverses direction.
        let near_floor = compute_engine_braking_decel(
            EngineBrakingMode::Strong, 1, 7200.0, idle, redline, 2.05, 0.0, 0.0, false, false, 1.0, 0.1,
        );
        assert!(2.05 - near_floor >= ENGINE_BRAKE_MIN_SPEED - 1e-5);
        assert_eq!(EngineBrakingMode::Off.next(), EngineBrakingMode::Normal);
        assert_eq!(EngineBrakingMode::Normal.next(), EngineBrakingMode::Strong);
        assert_eq!(EngineBrakingMode::Strong.next(), EngineBrakingMode::Off);
    }

    #[test]
    fn clutch_creep_throttle_drives_real_drivetrain_in_first_and_reverse_without_sliding() {
        // 1. All 4 strength levels strictly ordered: Off (0.0) < Gentle < Normal < Strong
        //    in both 1st gear (positive) and Reverse (negative magnitude).
        let f_off = compute_clutch_creep_throttle(ClutchCreepMode::Off, 1, 0.0, 0.0, 0.0, 0.0, false, false, false);
        let f_gentle = compute_clutch_creep_throttle(ClutchCreepMode::Gentle, 1, 0.0, 0.0, 0.0, 0.0, false, false, false);
        let f_normal = compute_clutch_creep_throttle(ClutchCreepMode::Normal, 1, 0.0, 0.0, 0.0, 0.0, false, false, false);
        let f_strong = compute_clutch_creep_throttle(ClutchCreepMode::Strong, 1, 0.0, 0.0, 0.0, 0.0, false, false, false);
        assert_eq!(f_off, 0.0);
        assert!(f_off < f_gentle && f_gentle < f_normal && f_normal < f_strong,
            "1st standstill creep must order Off < Gentle < Normal < Strong: {f_off}, {f_gentle}, {f_normal}, {f_strong}");

        let r_off = compute_clutch_creep_throttle(ClutchCreepMode::Off, -1, 0.0, 0.0, 0.0, 0.0, false, false, false);
        let r_gentle = compute_clutch_creep_throttle(ClutchCreepMode::Gentle, -1, 0.0, 0.0, 0.0, 0.0, false, false, false);
        let r_normal = compute_clutch_creep_throttle(ClutchCreepMode::Normal, -1, 0.0, 0.0, 0.0, 0.0, false, false, false);
        let r_strong = compute_clutch_creep_throttle(ClutchCreepMode::Strong, -1, 0.0, 0.0, 0.0, 0.0, false, false, false);
        assert_eq!(r_off, 0.0);
        assert!(r_off > r_gentle && r_gentle > r_normal && r_normal > r_strong,
            "Reverse standstill creep must order Off > Gentle > Normal > Strong (more negative): {r_off}, {r_gentle}, {r_normal}, {r_strong}");

        // 2. Per-level throttle ranges & speed caps (1st & Reverse).
        // Gentle: 0.05..=0.10, cap 1.0 m/s (1st) / 0.75 m/s (Rev)
        let g_mid = compute_clutch_creep_throttle(ClutchCreepMode::Gentle, 1, 0.5, 0.0, 0.0, 0.0, false, false, false);
        assert!((0.05..=0.10).contains(&f_gentle) && (0.05..=0.10).contains(&g_mid));
        assert!(f_gentle > g_mid);
        assert_eq!(compute_clutch_creep_throttle(ClutchCreepMode::Gentle, 1, CREEP_SPEED_FIRST_GENTLE, 0.0, 0.0, 0.0, false, false, false), 0.0);
        assert_eq!(compute_clutch_creep_throttle(ClutchCreepMode::Gentle, -1, -CREEP_SPEED_REVERSE_GENTLE, 0.0, 0.0, 0.0, false, false, false), 0.0);

        // Normal (default): 0.075..=0.145, cap 1.35 m/s (1st) / 1.0 m/s (Rev)
        let n_mid = compute_clutch_creep_throttle(ClutchCreepMode::Normal, 1, 0.65, 0.0, 0.0, 0.0, false, false, false);
        assert!((0.075..=0.145).contains(&f_normal) && (0.075..=0.145).contains(&n_mid));
        assert!(f_normal > n_mid);
        assert_eq!(compute_clutch_creep_throttle(ClutchCreepMode::Normal, 1, CREEP_SPEED_FIRST_NORMAL, 0.0, 0.0, 0.0, false, false, false), 0.0);
        assert_eq!(compute_clutch_creep_throttle(ClutchCreepMode::Normal, -1, -CREEP_SPEED_REVERSE_NORMAL, 0.0, 0.0, 0.0, false, false, false), 0.0);

        // Strong (v0.3.1): 0.10..=0.22, cap 1.9 m/s (1st) / 1.4 m/s (Rev)
        let t_mid = compute_clutch_creep_throttle(ClutchCreepMode::Strong, 1, 0.95, 0.0, 0.0, 0.0, false, false, false);
        let t_near = compute_clutch_creep_throttle(ClutchCreepMode::Strong, 1, 1.85, 0.0, 0.0, 0.0, false, false, false);
        let t_at = compute_clutch_creep_throttle(ClutchCreepMode::Strong, 1, CREEP_SPEED_FIRST_STRONG, 0.0, 0.0, 0.0, false, false, false);
        let t_over = compute_clutch_creep_throttle(ClutchCreepMode::Strong, 1, 2.5, 0.0, 0.0, 0.0, false, false, false);
        assert!((0.10..=0.22).contains(&f_strong) && (0.10..=0.22).contains(&t_mid) && (0.10..=0.22).contains(&t_near));
        assert!(f_strong > t_mid && t_mid > t_near);
        assert_eq!(t_at, 0.0);
        assert_eq!(t_over, 0.0);

        let r_mid = compute_clutch_creep_throttle(ClutchCreepMode::Strong, -1, -0.7, 0.0, 0.0, 0.0, false, false, false);
        let r_near = compute_clutch_creep_throttle(ClutchCreepMode::Strong, -1, -1.35, 0.0, 0.0, 0.0, false, false, false);
        assert!((-0.22..=-0.10).contains(&r_strong) && (-0.22..=-0.10).contains(&r_mid) && (-0.22..=-0.10).contains(&r_near));
        assert!(r_strong < r_mid && r_mid < r_near);
        assert_eq!(compute_clutch_creep_throttle(ClutchCreepMode::Strong, -1, -CREEP_SPEED_REVERSE_STRONG, 0.0, 0.0, 0.0, false, false, false), 0.0);
        assert_eq!(compute_clutch_creep_throttle(ClutchCreepMode::Strong, -1, -2.0, 0.0, 0.0, 0.0, false, false, false), 0.0);

        // 3. Uphill slope reduces creep target gently; steep wall (> 30%) stops creep.
        let flat_t = compute_clutch_creep_throttle(ClutchCreepMode::Normal, 1, 0.5, 0.0, 0.0, 0.0, false, false, false);
        let hill_t = compute_clutch_creep_throttle(ClutchCreepMode::Normal, 1, 0.5, 0.15, 0.0, 0.0, false, false, false);
        let wall_t = compute_clutch_creep_throttle(ClutchCreepMode::Normal, 1, 0.0, 0.35, 0.0, 0.0, false, false, false);
        assert!(flat_t > hill_t, "uphill creep ({hill_t}) should be gentler than flat ({flat_t})");
        assert_eq!(wall_t, 0.0, "extreme uphill should not creep");

        // 4. Stops immediately on Off, Brake, Throttle, Handbrake, Airborne, Stalled, Neutral, or 2nd+ gear.
        assert_eq!(compute_clutch_creep_throttle(ClutchCreepMode::Off, 1, 0.0, 0.0, 0.0, 0.0, false, false, false), 0.0);
        assert_eq!(compute_clutch_creep_throttle(ClutchCreepMode::Normal, 1, 0.0, 0.0, 0.0, 0.05, false, false, false), 0.0);
        assert_eq!(compute_clutch_creep_throttle(ClutchCreepMode::Normal, 1, 0.0, 0.0, 0.03, 0.0, false, false, false), 0.0);
        assert_eq!(compute_clutch_creep_throttle(ClutchCreepMode::Normal, 1, 0.0, 0.0, 0.0, 0.0, true, false, false), 0.0);
        assert_eq!(compute_clutch_creep_throttle(ClutchCreepMode::Normal, 1, 0.0, 0.0, 0.0, 0.0, false, true, false), 0.0);
        assert_eq!(compute_clutch_creep_throttle(ClutchCreepMode::Normal, 1, 0.0, 0.0, 0.0, 0.0, false, false, true), 0.0);
        assert_eq!(compute_clutch_creep_throttle(ClutchCreepMode::Normal, 0, 0.0, 0.0, 0.0, 0.0, false, false, false), 0.0);
        assert_eq!(compute_clutch_creep_throttle(ClutchCreepMode::Normal, 2, 0.0, 0.0, 0.0, 0.0, false, false, false), 0.0);

        // 5. Enum cycling & backward-compatible config migration (`mt.clutch_creep` bool -> enum).
        assert_eq!(ClutchCreepMode::Off.next(), ClutchCreepMode::Gentle);
        assert_eq!(ClutchCreepMode::Gentle.next(), ClutchCreepMode::Normal);
        assert_eq!(ClutchCreepMode::Normal.next(), ClutchCreepMode::Strong);
        assert_eq!(ClutchCreepMode::Strong.next(), ClutchCreepMode::Off);
        assert_eq!(ClutchCreepMode::from_stored(None, Some(true)), ClutchCreepMode::Normal);
        assert_eq!(ClutchCreepMode::from_stored(None, Some(false)), ClutchCreepMode::Off);
        assert_eq!(ClutchCreepMode::from_stored(None, None), ClutchCreepMode::Normal);
        assert_eq!(ClutchCreepMode::from_stored(Some(1), Some(true)), ClutchCreepMode::Gentle);
        assert_eq!(ClutchCreepMode::from_stored(Some(3), Some(false)), ClutchCreepMode::Strong);
        assert_eq!(ClutchCreepMode::from_u8(2), ClutchCreepMode::Normal);
    }

    #[test]
    fn shift_throttle_cut_toggle_bypasses_auto_shift_cut_while_preserving_neutral_and_clutch() {
        // 1. Shift Throttle Cut = On: upshift arms shift cut and disengages drivetrain briefly.
        assert!(should_apply_shift_cut(true, true));
        assert!(!should_apply_shift_cut(false, true));
        assert!(is_shift_cut_active(1000, 1065, true));
        assert!(!is_shift_cut_active(1065, 1065, true));
        assert!(should_disengage_drivetrain(2, false, true));

        // 2. Shift Throttle Cut = Off: upshift does NOT arm shift cut, and even a stale timer
        //    never activates shift cut or disengages an in-gear drive without clutch held.
        assert!(!should_apply_shift_cut(true, false));
        assert!(!should_apply_shift_cut(false, false));
        let in_cut_off = is_shift_cut_active(1000, 1065, false);
        assert!(!in_cut_off);
        assert!(!should_disengage_drivetrain(2, false, in_cut_off));
        assert!(!should_disengage_drivetrain(1, false, in_cut_off));
        assert!(!should_disengage_drivetrain(-1, false, in_cut_off));

        // 3. Neutral (gear == 0) and manual Clutch held (clutch_held == true) ALWAYS decouple
        //    the drivetrain even when Shift Throttle Cut is Off!
        assert!(should_disengage_drivetrain(0, false, in_cut_off));
        assert!(should_disengage_drivetrain(2, true, in_cut_off));
        assert!(should_disengage_drivetrain(1, true, in_cut_off));
        assert!(should_disengage_drivetrain(-1, true, in_cut_off));
    }

    #[test]
    fn instant_60hz_launch_handback_clears_disengaged_override_and_arms_on_frame_zero() {
        // 1. High-RPM clutch-drop / N -> 1st launch with throttle pinned:
        //    immediately overrides lingering disengaged KEY_THROTTLE=0.0 with full +1.0 drive,
        //    zero brake, and arms LaunchBiteState on frame 0!
        let act = resolve_instant_engagement_handback(
            false,
            true,
            LaunchBiteMode::Aggressive,
            0.88,
            true,
            1.0,
            0.0,
            0.0,
            false,
            false,
        );
        assert_eq!(
            act,
            InstantHandbackAction::LaunchDrive {
                cmd_throttle: 1.0,
                cmd_brake: 0.0,
                eff_throttle: 1.0,
                arm_launch: true,
                launch_rev_ratio: 0.88,
                launch_dir: 1,
            }
        );
        if let InstantHandbackAction::LaunchDrive {
            arm_launch,
            launch_rev_ratio,
            launch_dir,
            ..
        } = act
        {
            assert!(arm_launch);
            let mut bite = LaunchBiteState::default();
            bite.arm(5000, LaunchBiteMode::Aggressive, launch_rev_ratio, launch_dir);
            assert!(bite.is_active(5000));
            assert_eq!(bite.dir, 1);
        }

        // 2. Reverse burnout brake-release / N -> R launch:
        //    immediately releases KEY_BRAKE to 0.0 and drives full -1.0 reverse throttle on frame 0!
        let rev_act = resolve_instant_engagement_handback(
            true,
            true,
            LaunchBiteMode::Aggressive,
            0.80,
            true,
            1.0,
            0.0,
            0.0,
            false,
            false,
        );
        assert_eq!(
            rev_act,
            InstantHandbackAction::LaunchDrive {
                cmd_throttle: -1.0,
                cmd_brake: 0.0,
                eff_throttle: -1.0,
                arm_launch: true,
                launch_rev_ratio: 0.80,
                launch_dir: -1,
            }
        );

        // 3. Normal clutch release in 1st (low RPM / stale rev / LaunchBite Off):
        //    immediately clears lingering disengaged KEY_THROTTLE=0.0 back to PassThrough on frame 0!
        let normal_act = resolve_instant_engagement_handback(
            false,
            true,
            LaunchBiteMode::Aggressive,
            0.15,
            true,
            0.65,
            0.0,
            0.0,
            false,
            false,
        );
        assert_eq!(
            normal_act,
            InstantHandbackAction::ClearToPassThrough { eff_throttle: 0.65 }
        );

        let off_act = resolve_instant_engagement_handback(
            false,
            true,
            LaunchBiteMode::Off,
            0.95,
            true,
            1.0,
            0.0,
            0.0,
            false,
            false,
        );
        assert_eq!(
            off_act,
            InstantHandbackAction::ClearToPassThrough { eff_throttle: 1.0 }
        );

        // 4. Normal Reverse engagement without high revs: drives clean negative throttle, zero brake.
        let rev_norm = resolve_instant_engagement_handback(
            true,
            true,
            LaunchBiteMode::Aggressive,
            0.10,
            false,
            0.70,
            0.0,
            0.0,
            false,
            false,
        );
        assert_eq!(
            rev_norm,
            InstantHandbackAction::ReverseDrive {
                cmd_throttle: -0.70,
                cmd_brake: 0.0,
                eff_throttle: -0.70,
            }
        );
    }

    #[test]
    fn launch_bite_preserves_rpm_floor_delivers_decaying_boost_and_cancels_cleanly() {
        let idle = 95.0; // ~900 RPM
        let max = 750.0; // ~7160 RPM

        // 1. RPM floor preservation: dropping clutch / releasing burnout at 90% rev ratio keeps
        //    CEngine::omega high at launch and tapers smoothly instead of collapsing to 0 RPM!
        let floor_start = compute_launch_omega_floor(idle, max, 0.90, 1.0);
        let floor_mid = compute_launch_omega_floor(idle, max, 0.90, 0.5);
        let floor_end = compute_launch_omega_floor(idle, max, 0.90, 0.0);
        assert!(floor_start > idle + 0.70 * (max - idle), "launch start should hold high RPM: {floor_start}");
        assert!(floor_start > floor_mid && floor_mid > floor_end && floor_end > idle);

        // 2. LaunchBiteState arming, timing, and cancellation.
        let mut bite = LaunchBiteState::default();
        // Below 35% rev threshold: refuses to arm.
        bite.arm(1000, LaunchBiteMode::Aggressive, 0.25, 1);
        assert!(!bite.is_active(1000));
        // Off mode: refuses to arm.
        bite.arm(1000, LaunchBiteMode::Off, 0.90, 1);
        assert!(!bite.is_active(1000));
        // Aggressive mode at 85% rev ratio: arms for 750 ms.
        bite.arm(1000, LaunchBiteMode::Aggressive, 0.85, 1);
        assert!(bite.is_active(1000));
        assert!((bite.remaining_frac(1000) - 1.0).abs() < 1e-4);
        assert!((bite.remaining_frac(1375) - 0.5).abs() < 1e-2);
        assert!(!bite.is_active(1750));

        // Normal mode arms for 550 ms.
        let mut norm_bite = LaunchBiteState::default();
        norm_bite.arm(2000, LaunchBiteMode::Normal, 0.80, -1);
        assert!(norm_bite.is_active(2549));
        assert!(!norm_bite.is_active(2550));
        norm_bite.cancel();
        assert!(!norm_bite.is_active(2100));

        // 3. Longitudinal launch impulse: Aggressive > Normal > Off, decays over time & speed,
        //    works for both 1st gear and Reverse, cancels when throttle released.
        let dv_aggr = compute_launch_bite_dv(LaunchBiteMode::Aggressive, 1.0, 1.0, 1.0, 0.0, false, 0.016);
        let dv_norm = compute_launch_bite_dv(LaunchBiteMode::Normal, 1.0, 1.0, 1.0, 0.0, false, 0.016);
        let dv_off = compute_launch_bite_dv(LaunchBiteMode::Off, 1.0, 1.0, 1.0, 0.0, false, 0.016);
        let dv_late = compute_launch_bite_dv(LaunchBiteMode::Aggressive, 1.0, 1.0, 0.25, 8.0, false, 0.016);
        let dv_no_thr = compute_launch_bite_dv(LaunchBiteMode::Aggressive, 1.0, 0.0, 1.0, 0.0, false, 0.016);
        let dv_rev = compute_launch_bite_dv(LaunchBiteMode::Aggressive, 0.85, 1.0, 1.0, 0.0, true, 0.016);
        let dv_rev_cap = compute_launch_bite_dv(LaunchBiteMode::Aggressive, 0.85, 1.0, 1.0, 10.0, true, 0.016);

        assert!((dv_aggr / 0.016 - 9.5).abs() < 0.1, "Aggressive peak should be ~9.5 m/s², got {}", dv_aggr / 0.016);
        assert!((dv_norm / 0.016 - 5.5).abs() < 0.1, "Normal peak should be ~5.5 m/s², got {}", dv_norm / 0.016);
        assert_eq!(dv_off, 0.0);
        assert!(dv_aggr > dv_norm && dv_norm > dv_late && dv_late > 0.0);
        assert_eq!(dv_no_thr, 0.0, "releasing throttle must produce zero launch boost");
        assert!(dv_rev > 0.1, "Reverse launch / burnout release should deliver strong bite: {dv_rev}");
        assert_eq!(dv_rev_cap, 0.0, "Reverse launch must taper to 0 once caught up to gear speed");

        // 4. Airborne detector catches flipped cars & high jumps while keeping grounded slopes active.
        assert!(!is_vehicle_airborne(0.98, 10.5, Some(10.0), 0.2, 0.05, 15.0));
        assert!(is_vehicle_airborne(0.20, 10.5, Some(10.0), 0.0, 0.0, 0.0));
        assert!(is_vehicle_airborne(0.99, 13.0, Some(10.0), -2.0, 0.0, 15.0));
        assert_eq!(LaunchBiteMode::Off.next(), LaunchBiteMode::Normal);
        assert_eq!(LaunchBiteMode::Normal.next(), LaunchBiteMode::Aggressive);
        assert_eq!(LaunchBiteMode::Aggressive.next(), LaunchBiteMode::Off);
    }

    #[test]
    fn tach_smooth_fast_rise_smooth_decay_dt_invariant_and_safe() {
        // 1. `#![no_std]` exp_neg_f32 accuracy vs f32::exp(-x) across [0.0, 20.0].
        for &x in &[0.0f32, 0.01, 0.1, 0.25, 0.5, 1.0, 2.5, 5.0, 10.0, 19.5] {
            let approx = exp_neg_f32(x);
            let exact = (-x).exp();
            assert!(
                (approx - exact).abs() < 1e-5,
                "exp_neg_f32({x}) = {approx}, expected {exact}"
            );
        }
        assert_eq!(exp_neg_f32(-3.0), 1.0);
        assert_eq!(exp_neg_f32(25.0), 0.0);
        assert_eq!(exp_neg_f32(f32::NAN), 0.0);

        // 2. Fast rise on rev-up vs smoother decay on rev-down (same dt = 1/60 s).
        let dt_60 = 1.0 / 60.0;
        let rose = step_tach_smooth(0.20, 0.80, dt_60, false);
        let fell = step_tach_smooth(0.80, 0.20, dt_60, false);
        let rise_delta = rose - 0.20;
        let fall_delta = 0.80 - fell;
        assert!(
            rise_delta > fall_delta && rise_delta > 0.20 && fall_delta > 0.10,
            "attack ({rise_delta}) should be faster than decay ({fall_delta})"
        );
        // Zero overshoot: stays strictly between current and target.
        assert!(rose > 0.20 && rose < 0.80);
        assert!(fell < 0.80 && fell > 0.20);

        // 3. Frame-rate independence (dt-invariance): 2 steps of dt/2 == 1 step of dt,
        //    and 4 steps of 1/240s == 1 step of 1/60s for both attack and decay.
        let one_step_up = step_tach_smooth(0.15, 0.95, 1.0 / 60.0, false);
        let mut four_steps_up = 0.15;
        for _ in 0..4 {
            four_steps_up = step_tach_smooth(four_steps_up, 0.95, 1.0 / 240.0, false);
        }
        assert!(
            (one_step_up - four_steps_up).abs() < 1e-4,
            "dt-invariance failed on rise: 1x={one_step_up} vs 4x={four_steps_up}"
        );

        let one_step_down = step_tach_smooth(0.95, 0.15, 1.0 / 60.0, false);
        let mut four_steps_down = 0.95;
        for _ in 0..4 {
            four_steps_down = step_tach_smooth(four_steps_down, 0.15, 1.0 / 240.0, false);
        }
        assert!(
            (one_step_down - four_steps_down).abs() < 1e-4,
            "dt-invariance failed on decay: 1x={one_step_down} vs 4x={four_steps_down}"
        );

        // 4. Clean snap on reset or large dt (e.g. vehicle switch / pause).
        assert_eq!(step_tach_smooth(0.12, 0.87, dt_60, true), 0.87);
        assert_eq!(step_tach_smooth(0.12, 0.87, 0.30, false), 0.87);

        // 5. Clamping to 0.0..=1.0 and zero NaN / Inf propagation.
        assert_eq!(step_tach_smooth(0.5, 1.5, dt_60, true), 1.0);
        assert_eq!(step_tach_smooth(0.5, -0.5, dt_60, true), 0.0);
        assert_eq!(step_tach_smooth(f32::NAN, 0.65, dt_60, false), 0.65);
        assert_eq!(step_tach_smooth(0.5, f32::NAN, dt_60, true), 0.0);
        let nan_target_step = step_tach_smooth(0.5, f32::NAN, dt_60, false);
        assert!(nan_target_step.is_finite() && (0.0..0.5).contains(&nan_target_step));
        assert_eq!(step_tach_smooth(0.5, 0.8, f32::NAN, false), 0.8);
        assert_eq!(step_tach_smooth(0.5, 0.8, 0.0, false), 0.5);
        assert_eq!(step_tach_smooth(0.5, 0.8, -0.01, false), 0.5);
    }

    #[test]
    fn per_vehicle_tachometer_redline_normalization_matches_vehicle_rpm_band() {
        let rpm_to_omega = |rpm: f32| rpm / RAD_S_TO_RPM;

        // 1. Low-rev diesel truck: CEngine +0x70 reports 7200 RPM, but the vehicle's actual
        //    CTransmission::Update rev-limiter is 4500 RPM (idle 750 RPM).
        let truck_idle = rpm_to_omega(750.0);
        let truck_trans_max = rpm_to_omega(4500.0);
        let stale_eng_max = rpm_to_omega(7200.0);
        let (ratio_redline_entry, rpm_entry, redline_rpm, _) = compute_tach_telemetry(
            rpm_to_omega(3870.0),
            truck_idle,
            stale_eng_max,
            truck_idle,
            truck_trans_max,
            0.0,
        )
        .unwrap();
        assert!((redline_rpm - 4500.0).abs() < 2.0);
        assert!((rpm_entry - 3870.0).abs() < 2.0);
        assert!(
            (ratio_redline_entry - 0.86).abs() < 0.01,
            "truck 86% rev-limit should land on the 0.86 redline tick, got {ratio_redline_entry}"
        );
        let (ratio_hard_cut, rpm_cut, _, _) = compute_tach_telemetry(
            truck_trans_max,
            truck_idle,
            stale_eng_max,
            truck_idle,
            truck_trans_max,
            0.0,
        )
        .unwrap();
        assert!((rpm_cut - 4500.0).abs() < 2.0);
        assert!((ratio_hard_cut - 1.0).abs() < 1e-4);

        // 2. High-rev sportbike: CEngine +0x70 reports 7500 RPM, but CTransmission::Update
        //    revs cleanly to 11500 RPM (idle 1300 RPM). At 7500 RPM the bar must NOT pin redline!
        let bike_idle = rpm_to_omega(1300.0);
        let bike_trans_max = rpm_to_omega(11500.0);
        let bike_eng_max = rpm_to_omega(7500.0);
        let (ratio_mid, _, bike_redline, _) = compute_tach_telemetry(
            rpm_to_omega(7500.0),
            bike_idle,
            bike_eng_max,
            bike_idle,
            bike_trans_max,
            0.0,
        )
        .unwrap();
        assert!((bike_redline - 11500.0).abs() < 2.0);
        assert!(
            ratio_mid < 0.70,
            "sportbike at 7500/11500 RPM must stay well below 0.86 redline, got {ratio_mid}"
        );
        let (ratio_bike_red, _, _, _) = compute_tach_telemetry(
            rpm_to_omega(10350.0),
            bike_idle,
            bike_eng_max,
            bike_idle,
            bike_trans_max,
            0.0,
        )
        .unwrap();
        assert!(
            (0.86..=0.95).contains(&ratio_bike_red),
            "sportbike at 90% of 11500 RPM should sit inside visual redline zone, got {ratio_bike_red}"
        );

        // 3. Vehicle that revs past CTransmission::Update's upshift omega in manual mode:
        //    observed peak expands cleanly so `trans_max` sits in the 0.86..0.95 redline band
        //    and actual hard cut sits at 1.00.
        let car_idle = rpm_to_omega(900.0);
        let car_trans_max = rpm_to_omega(6200.0);
        let car_actual_cut = rpm_to_omega(6900.0);
        let (cut_ratio, _, expanded_redline, peak) = compute_tach_telemetry(
            car_actual_cut,
            car_idle,
            car_trans_max,
            car_idle,
            car_trans_max,
            0.0,
        )
        .unwrap();
        assert!((peak - car_actual_cut).abs() < 1e-3);
        assert!((expanded_redline - 6900.0).abs() < 2.0);
        assert!((cut_ratio - 1.0).abs() < 1e-4);
        let (shift_point_ratio, _, _, _) = compute_tach_telemetry(
            car_trans_max,
            car_idle,
            car_trans_max,
            car_idle,
            car_trans_max,
            peak,
        )
        .unwrap();
        assert!(
            (0.86..=0.95).contains(&shift_point_ratio),
            "upshift point after peak expansion should land in 0.86..0.95 redline zone, got {shift_point_ratio}"
        );
    }

    #[test]
    fn auto_clutch_while_armed_overrides_manual_clutch_and_restores_when_unarmed() {
        // Armed + Auto-Clutch While Armed ON:
        // - Effective clutch mode switches from Manual -> Auto.
        // - Effective controller clutch switches from RbR1 -> Off (RB/R1 fires weapon, never suppressed).
        // - ALL manual clutch inputs (RB/R1, Shift, bound clutch key, tap-to-clutch latch) are ignored.
        assert!(is_armed_auto_clutch_override(true, true));
        assert_eq!(effective_clutch_mode(ClutchMode::Manual, true, true), ClutchMode::Auto);
        assert_eq!(
            effective_controller_clutch(ControllerClutch::RbR1, armed_clutch_block(true, ControllerClutch::RbR1, true)),
            ControllerClutch::Off
        );
        assert_eq!(
            effective_controller_clutch(ControllerClutch::LbL1, armed_clutch_block(true, ControllerClutch::LbL1, true)),
            ControllerClutch::Off
        );
        assert!(!is_clutch_engaged_state_with_override(
            ClutchMode::Manual,
            true,
            1000,
            1250, // active tap latch
            true, // Shift held
            true, // bound clutch key held
            true, // RB/R1 held to shoot
        ));

        // Unarmed + Auto-Clutch While Armed ON:
        // - Full Manual Clutch + RB/R1 controller clutch resume immediately.
        assert!(!is_armed_auto_clutch_override(true, false));
        assert_eq!(effective_clutch_mode(ClutchMode::Manual, true, false), ClutchMode::Manual);
        assert_eq!(
            effective_controller_clutch(ControllerClutch::RbR1, armed_clutch_block(true, ControllerClutch::RbR1, false)),
            ControllerClutch::RbR1
        );
        assert!(is_clutch_engaged_state_with_override(
            ClutchMode::Manual,
            false,
            1000,
            0,
            false,
            false,
            true, // RB/R1 held as clutch
        ));
        assert!(is_clutch_engaged_state_with_override(
            ClutchMode::Manual,
            false,
            1000,
            0,
            true, // Shift held as clutch
            false,
            false,
        ));

        // Armed + Auto-Clutch While Armed OFF (user opted out), v0.4.6:
        // - Manual Clutch stays Manual, and Shift keeps working while armed.
        // - An R1/L1 clutch button is still blocked: while armed it is fire/aim, never the clutch.
        assert!(!is_armed_auto_clutch_override(false, true));
        assert_eq!(effective_clutch_mode(ClutchMode::Manual, false, true), ClutchMode::Manual);
        assert!(armed_clutch_block(false, ControllerClutch::RbR1, true));
        assert_eq!(
            effective_controller_clutch(ControllerClutch::RbR1, armed_clutch_block(false, ControllerClutch::RbR1, true)),
            ControllerClutch::Off
        );
        assert!(!armed_clutch_block(false, ControllerClutch::Off, true));
        assert!(is_clutch_engaged_state_with_override(
            ClutchMode::Manual,
            armed_clutch_block(false, ControllerClutch::Off, true),
            1000,
            0,
            true, // Shift held as clutch
            false,
            false,
        ));
    }

    /// v0.4.6: the armed combination from bobinson's 0.4.5 log. Press #14 had `game_armed=1
    /// armed_grace=1` with `Auto-Clutch While Armed` off and R1 as the clutch, yet `armed=0
    /// allowed=1`: the setting alone decided, so the drive-by shot opened the clutch.
    #[test]
    fn armed_inputs_combine_and_block_a_weapon_button_clutch() {
        // Every armed input alone makes the driver armed.
        let now = 10_000;
        assert!(armed_signal(true, now, 0, false)); // weapon in hand / IS_PED_ARMED / aim camera
        assert!(armed_signal(false, now, now + 1, false)); // 1.5 s weapon grace
        assert!(armed_signal(false, now, 0, true)); // L1 aim held or within 0.3 s of release
        assert!(!armed_signal(false, now, now, false)); // grace ran out, nothing held
        // L1 aim grace: held, then let go; armed for AIM_GRACE_MS more.
        let mut until = 0;
        assert!(step_aim_grace(true, now, &mut until));
        assert!(step_aim_grace(false, now + AIM_GRACE_MS - 1, &mut until));
        assert!(!step_aim_grace(false, now + AIM_GRACE_MS, &mut until));

        // Press #14: game_armed=1, armed_grace=1, setting off, R1 clutch -> blocked.
        let armed = armed_signal(true, now, now + ARMED_GRACE_MS, false);
        assert!(armed);
        for setting in [false, true] {
            assert!(armed_clutch_block(setting, ControllerClutch::RbR1, armed));
            assert!(armed_clutch_block(setting, ControllerClutch::LbL1, armed));
            assert!(!armed_clutch_block(setting, ControllerClutch::RbR1, false));
        }
        // No pad clutch: blocked only with the setting on.
        assert!(!armed_clutch_block(false, ControllerClutch::Off, armed));
        assert!(armed_clutch_block(true, ControllerClutch::Off, armed));

        // The press gate: an R1 press that starts armed (any source: pad, game action or a key)
        // stays ignored until released, even when the armed state ends mid-press.
        let mut ignored = false;
        assert!(!step_armed_clutch_gate(armed_clutch_block(false, ControllerClutch::RbR1, true), true, &mut ignored));
        assert!(!step_armed_clutch_gate(armed_clutch_block(false, ControllerClutch::RbR1, false), true, &mut ignored));
        assert!(step_armed_clutch_gate(false, false, &mut ignored));
        assert!(step_armed_clutch_gate(armed_clutch_block(false, ControllerClutch::RbR1, false), true, &mut ignored));
        // A press that started unarmed is cut the moment the driver becomes armed (a shot).
        let mut ignored = false;
        assert!(step_armed_clutch_gate(false, true, &mut ignored));
        assert!(!step_armed_clutch_gate(true, true, &mut ignored));
    }

    #[test]
    fn v046_rev_trace_line_round_trips() {
        let b = rev_trace_bits([0.0, 0.0, 0.8, 1.0, 0.0], 0.0, false, 1.0, 0, true, true);
        assert_eq!(
            rev_trace_line(b),
            "throttle=1.00 frontend_rt=0.00 accel=0.00 fly_up/car_accel=0.80 context_rt=1.00 pad_rt=0.00 w=0 gear=0 clutch=1 free_rev=1"
        );
        assert!(rev_trace_line(rev_trace_bits([0.0; 5], 0.0, true, 1.0, -1, false, true)).contains("w=1 gear=-1"));
    }

    /// v0.4.6: in a car a native DualSense's R2 drives `INPUT_VEH_ACCELERATE` and also
    /// `INPUT_VEH_FLY_THROTTLE_UP` / `INPUT_CONTEXT_RT`, which the mod never disables, so the
    /// free-rev throttle still reads while accelerate is disabled in Neutral / clutch-in.
    #[test]
    fn throttle_reads_r2_while_accelerate_is_disabled() {
        let disabled_accel = |c: Control| -> f32 {
            if c.hash() == CTRL_VEH_ACCELERATE.hash() || c.hash() == CTRL_FRONTEND_RT.hash() {
                0.0
            } else if c.hash() == CTRL_VEH_FLY_THROTTLE_UP.hash() {
                0.7
            } else {
                0.0
            }
        };
        assert!((game_throttle_value(disabled_accel) - 0.7).abs() < 1e-6);
        let ctx_only = |c: Control| if c.hash() == CTRL_CONTEXT_RT.hash() { 0.4 } else { 0.0 };
        assert!((game_throttle_value(ctx_only) - 0.4).abs() < 1e-6);
        assert_eq!(game_throttle_value(|_| 0.0), 0.0);
        assert_eq!(game_throttle_value(|_| 3.0), 1.0);
    }

    /// v0.4.8: the engine sound hears the driver's free-rev throttle, never less than the game's.
    #[test]
    fn engine_sound_throttle_takes_free_rev_value() {
        assert_eq!(audio_free_rev_throttle(0.0, 0.8), 0.8);
        assert_eq!(audio_free_rev_throttle(0.3, 0.0), 0.3);
        assert_eq!(audio_free_rev_throttle(0.0, 1.7), 1.0);
        assert_eq!(audio_free_rev_throttle(f32::NAN, f32::NAN), 0.0);
        assert_eq!(audio_free_rev_throttle(0.0, -0.5), 0.0);
    }

    /// v0.4.8: one pop per high-rev lift-off, none on a low-rev lift-off or outside free-rev,
    /// and a cooldown between pops.
    #[test]
    fn lift_off_pop_fires_once_on_high_rev_lift() {
        let (mut armed, mut last) = (false, 0u64);
        // Rev up: arms, no pop yet.
        assert!(!lift_off_pop_step(&mut armed, &mut last, 1000, true, 1.0, 0.8));
        assert!(armed);
        // Partial lift above the lift threshold: still armed, no pop.
        assert!(!lift_off_pop_step(&mut armed, &mut last, 1050, true, 0.3, 0.8));
        assert!(armed);
        // Lift-off at high revs: one pop.
        assert!(lift_off_pop_step(&mut armed, &mut last, 1100, true, 0.0, 0.75));
        assert!(!armed);
        assert!(!lift_off_pop_step(&mut armed, &mut last, 1116, true, 0.0, 0.7));
        // Quick re-blip within the cooldown: arms but does not pop.
        assert!(!lift_off_pop_step(&mut armed, &mut last, 1300, true, 1.0, 0.8));
        assert!(!lift_off_pop_step(&mut armed, &mut last, 1400, true, 0.0, 0.8));
        // After the cooldown it pops again.
        assert!(!lift_off_pop_step(&mut armed, &mut last, 2100, true, 1.0, 0.9));
        assert!(lift_off_pop_step(&mut armed, &mut last, 2200, true, 0.0, 0.9));
    }

    #[test]
    fn lift_off_pop_needs_revs_and_free_rev() {
        let (mut armed, mut last) = (false, 0u64);
        // Low revs: never arms.
        assert!(!lift_off_pop_step(&mut armed, &mut last, 1000, true, 1.0, 0.2));
        assert!(!lift_off_pop_step(&mut armed, &mut last, 1100, true, 0.0, 0.2));
        // Armed, then the revs fell before the lift: no pop.
        assert!(!lift_off_pop_step(&mut armed, &mut last, 1200, true, 1.0, 0.8));
        assert!(!lift_off_pop_step(&mut armed, &mut last, 1300, true, 0.0, 0.3));
        // Armed, then the clutch was let out (not free-revving): disarmed, no pop.
        assert!(!lift_off_pop_step(&mut armed, &mut last, 1400, true, 1.0, 0.8));
        assert!(!lift_off_pop_step(&mut armed, &mut last, 1450, false, 0.0, 0.8));
        assert!(!armed);
        assert!(!lift_off_pop_step(&mut armed, &mut last, 1500, true, 0.0, 0.8));
    }

    #[test]
    fn v0422_analog_clutch_engagement_curve_and_ttl_expiry() {
        // Released or within 10% deadband -> 1.0 (fully coupled, zero effect on keyboard/pad users).
        assert_eq!(analog_clutch_engagement(0.0), 1.0);
        assert_eq!(analog_clutch_engagement(0.08), 1.0);
        assert_eq!(analog_clutch_engagement(0.10), 1.0);
        assert_eq!(analog_clutch_engagement(f32::NAN), 1.0);
        assert_eq!(analog_clutch_engagement(-0.5), 1.0);

        // Bite zone (10%..70%): strictly monotonic slip from 1.0 down toward 0.05.
        let bite_low = analog_clutch_engagement(0.25);
        let bite_mid = analog_clutch_engagement(0.40);
        let bite_hi = analog_clutch_engagement(0.65);
        assert!(bite_low < 1.0 && bite_low > bite_mid);
        assert!(bite_mid > bite_hi && bite_hi >= 0.05);

        // Past disengage threshold (70%+) -> fully open (0.0).
        assert_eq!(analog_clutch_engagement(0.70), 0.0);
        assert_eq!(analog_clutch_engagement(1.0), 0.0);
        assert_eq!(analog_clutch_engagement(1.5), 0.0);

        // TTL expiry prevents stuck clutch if wheel mod unloads or stops updating.
        let bits = 0.85f32.to_bits();
        assert_eq!(ext_clutch_pedal_at(1200, 0, bits), 0.0);
        assert!((ext_clutch_pedal_at(1200, 1000, bits) - 0.85).abs() < 1e-6);
        assert!((ext_clutch_pedal_at(1500, 1000, bits) - 0.85).abs() < 1e-6);
        assert_eq!(ext_clutch_pedal_at(1501, 1000, bits), 0.0);

        // Atomic write/read helper.
        let (eng, dis) = set_ext_clutch_raw(2000, 0.80);
        assert_eq!(eng, 0.0);
        assert!(dis);
        assert!((ext_clutch_pedal_now(2100) - 0.80).abs() < 1e-6);
        let (eng2, dis2) = set_ext_clutch_raw(2200, 0.0);
        assert_eq!(eng2, 1.0);
        assert!(!dis2);
        assert_eq!(ext_clutch_pedal_now(2200), 0.0);
    }

    #[test]
    fn v0422_h_shifter_maps_auto_selector_cleanly() {
        assert_eq!(auto_sel_from_h_shifter(-1), AutoSel::R);
        assert_eq!(auto_sel_from_h_shifter(0), AutoSel::N);
        assert_eq!(auto_sel_from_h_shifter(1), AutoSel::L1);
        assert_eq!(auto_sel_from_h_shifter(2), AutoSel::L2);
        assert_eq!(auto_sel_from_h_shifter(3), AutoSel::D);
        assert_eq!(auto_sel_from_h_shifter(6), AutoSel::D);
    }
}
