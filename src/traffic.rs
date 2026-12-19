//! Patient Traffic (v0.4.23 beta): AI drivers queued behind the player's stopped car wait there,
//! as they wait behind another AI car, instead of pulling around or nudging into it.
//!
//! Why the game is impatient with the player (game 1.0.2.1, read from its code): when a driver's
//! way is blocked by a slow car (under 3 m/s), it checks that car's vehicle intelligence. A car
//! whose intelligence says it is waiting at a junction (junction command 3 with a junction set)
//! is "in the queue" and the driver waits; anything else is an obstruction and the driver is free
//! to steer around it. Every AI car carries that intelligence (vehicle component 17); the
//! player's car has none, so to the cars behind it the player is always an obstruction, also at a
//! red light. The fix gives those drivers the game's own short brake order instead
//! (`TASK_VEHICLE_TEMP_ACTION`, action 6 "brake until the time ends", issued on the vehicle only:
//! the driver keeps its own drive task and carries on when the order runs out). It is renewed
//! twice a second while the player stays stopped, so the queue behind behaves as it would behind
//! an AI car, and ends on its own within a second of the player pulling away.

use alloc::vec::Vec;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use viper::{Game, Result, Vec3, Vehicle};
use viper_rt::command::{Args, Handle};
use viper_rt::sys;

/// `TASK::TASK_VEHICLE_TEMP_ACTION` (ped, vehicle, action, ms). With no ped it puts the order on
/// the vehicle's own task slot and leaves the driver's task alone.
const TASK_VEHICLE_TEMP_ACTION: u64 = 0x4CC6_1ED6_3BD6_2311;
/// `ENTITY::IS_ENTITY_A_MISSION_ENTITY` (entity) -> bool: a script owns it (missions, other mods).
const IS_ENTITY_A_MISSION_ENTITY: u64 = 0xB24B_442E_EC7E_6F09;
/// `PED::IS_PED_A_PLAYER` (ped) -> bool.
const IS_PED_A_PLAYER: u64 = 0x7393_4974_EDAC_B3CB;

/// Temp action 6: brake and hold until the time runs out (the vehicle temp-action factory builds
/// the same brake task for 4, 5, 6, 25, 26 and 27 with different stop modes).
const ACTION_BRAKE_FOR_TIME: i32 = 6;
/// How long each brake order lasts. The tick renews it every ~500 ms; a little over two ticks so a
/// late tick does not let a driver slip out, short enough that the queue moves off ~1 s after the
/// player does.
const HOLD_MS: i32 = 1_100;
/// The player counts as stopped below this speed (m/s), and as moving again above `MOVING_MPS`.
const STOPPED_MPS: f32 = 1.0;
const MOVING_MPS: f32 = 2.0;
/// The queue: cars behind the player's car within this distance (m), in its lane, facing its way.
const QUEUE_BEHIND_M: f32 = 30.0;
/// How far to the side a queued car may sit (m). Measured: a car stopped 2.9 m off the player's
/// centre line was blocked by it and pulled around after ~25 s; the next lane's cars pass 3.3 m+ out.
const QUEUE_HALF_WIDTH_M: f32 = 3.0;
/// At most this far off the player's heading (cos of 30 degrees).
const SAME_WAY_COS: f32 = 0.866;
/// Cars coming up the lane are braked too, up to this speed (m/s): measured, cars that reach the
/// stopped player at 15-20 m/s never slow down and swerve past it in its own lane. The brake order
/// takes a car from 13 m/s to a stop in about a second, so from 30 m back that ends behind the
/// player; faster than this it is left to the game.
const QUEUED_MPS: f32 = 20.0;
/// Most cars held at once.
const MAX_HELD: usize = 8;

/// The menu settings (store keys `traffic.patient`, `traffic.patience_s`).
pub static ENABLED: AtomicBool = AtomicBool::new(false);
/// After this many seconds stopped the cars behind may go around after all (a car parked in a
/// lane should not block the road forever). 0: no limit.
pub static PATIENCE_S: AtomicU32 = AtomicU32::new(60);
/// The choices the menu cycles through.
pub const PATIENCE_STEPS: [u32; 5] = [30, 60, 120, 300, 0];

pub fn patience_label(s: u32) -> &'static str {
    match s {
        30 => "30 s",
        60 => "1 min",
        120 => "2 min",
        300 => "5 min",
        _ => "No limit",
    }
}

pub fn next_patience(s: u32) -> u32 {
    let i = PATIENCE_STEPS.iter().position(|&v| v == s).unwrap_or(1);
    PATIENCE_STEPS[(i + 1) % PATIENCE_STEPS.len()]
}

/// What the tick keeps between runs.
#[derive(Default)]
pub struct Traffic {
    /// When the player's car came to a stop (ms), 0 while it moves.
    stopped_since: u64,
    /// Cars held on the last tick (for the status row and the log).
    pub held: usize,
    /// Whether this stop was logged yet (one line per stop that holds anyone).
    logged_stop: bool,
    last_err: Option<viper::Error>,
}

/// One tick (~2 Hz): cheap when off, on foot or moving (one player read).
pub fn tick(g: &Game<'_>, t: &mut Traffic) -> Result<()> {
    t.held = 0;
    if !ENABLED.load(Ordering::Relaxed) {
        t.stopped_since = 0;
        return Ok(());
    }
    let me = g.player()?;
    let Some(car) = me.vehicle()? else {
        t.stopped_since = 0;
        return Ok(());
    };
    match car.driver()? {
        Some(d) if d.address() == me.address() => {}
        _ => {
            t.stopped_since = 0;
            return Ok(());
        }
    }
    let speed = car.speed()?;
    let now = sys::now_ms();
    if speed > MOVING_MPS || (t.stopped_since == 0 && speed > STOPPED_MPS) {
        t.stopped_since = 0;
        return Ok(());
    }
    if t.stopped_since == 0 {
        t.stopped_since = now;
        t.logged_stop = false;
    }
    let limit = PATIENCE_S.load(Ordering::Relaxed);
    if limit != 0 && now.saturating_sub(t.stopped_since) > u64::from(limit) * 1_000 {
        return Ok(());
    }
    if car.wheel_count().unwrap_or(0) < 2 {
        return Ok(());
    }

    let here = car.position()?;
    let [_, fwd, _] = car.basis()?;
    let fl = Vec3::new(fwd.x, fwd.y, 0.0).length();
    if fl < 0.5 {
        return Ok(());
    }
    let (fx, fy) = (fwd.x / fl, fwd.y / fl);
    let (mut seen, mut skipped) = (0usize, 0usize);
    let mut queue: Vec<(f32, Vehicle<'_>)> = Vec::new();
    for v in g.nearby_vehicles(QUEUE_BEHIND_M + 5.0)? {
        let Ok(p) = v.position() else { continue };
        let (dx, dy) = (p.x - here.x, p.y - here.y);
        let ahead = dx * fx + dy * fy;
        let side = dx * fy - dy * fx;
        if !(-QUEUE_BEHIND_M..-1.5).contains(&ahead) || side.abs() > QUEUE_HALF_WIDTH_M || (p.z - here.z).abs() > 4.0 {
            continue;
        }
        let Ok([_, vf, _]) = v.basis() else { continue };
        let vl = Vec3::new(vf.x, vf.y, 0.0).length();
        if vl < 0.5 || (vf.x * fx + vf.y * fy) / vl < SAME_WAY_COS {
            continue;
        }
        if v.speed().unwrap_or(99.0) > QUEUED_MPS {
            continue;
        }
        seen += 1;
        queue.push((-ahead, v));
    }
    queue.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(core::cmp::Ordering::Equal));

    for (dist, v) in queue.into_iter().take(MAX_HELD) {
        let Ok(Some(driver)) = v.driver() else { continue };
        let (Ok(vh), Ok(dh)) = (v.handle(), driver.handle()) else { continue };
        // Leave players and anything a script owns (mission traffic, other mods' cars) alone.
        if call_bool(g, IS_PED_A_PLAYER, dh) != Some(false)
            || call_bool(g, IS_ENTITY_A_MISSION_ENTITY, vh) != Some(false)
        {
            skipped += 1;
            continue;
        }
        let mut a = Args::new();
        a.handle(Handle::NONE).handle(vh).i32(ACTION_BRAKE_FOR_TIME).i32(HOLD_MS);
        // SAFETY: (ped handle, vehicle handle, i32 action, i32 ms), as the command's handler
        // reads them (game 0x1444CA420); a null ped puts the order on the vehicle only.
        if unsafe { g.call_by_hash(TASK_VEHICLE_TEMP_ACTION, &a, 0) }.is_none() {
            return Ok(());
        }
        t.held += 1;
        if !t.logged_stop {
            t.logged_stop = true;
            viper::log!(
                "patient traffic: stopped {} s, holding the car {dist:.1} m behind ({seen} queued, {skipped} left alone: players, script cars)",
                now.saturating_sub(t.stopped_since) / 1_000
            );
        }
    }
    Ok(())
}

/// The timer's entry: logs an error once per change instead of every tick.
pub fn run(g: &Game<'_>, t: &mut Traffic) {
    match tick(g, t) {
        Ok(()) => t.last_err = None,
        Err(e) => {
            if t.last_err.as_ref() != Some(&e) {
                viper::log!("patient traffic: tick stopped early: {e:?}");
            }
            t.last_err = Some(e);
        }
    }
}

fn call_bool(g: &Game<'_>, hash: u64, h: Handle) -> Option<bool> {
    let mut a = Args::new();
    a.handle(h);
    // SAFETY: both commands take one entity handle and return a bool.
    unsafe { g.call_by_hash(hash, &a, 1) }.map(|r| r.bool())
}
