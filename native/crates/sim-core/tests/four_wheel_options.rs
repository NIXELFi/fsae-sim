//! The 4-wheel's options to try (2026-12-22): the diff's ramps on net torque
//! (`SuspensionParams::net_diff_torque`) and more longitudinal grip. Off, the
//! car is the shipped one (`double_track_frozen.rs` holds that to the last
//! digit); on, they do what they say; the bicycle never sees the first, and
//! the rig applies the second to the 4-wheel only (its own test).

use sim_core::prelude::*;
use std::f64::consts::PI;

const DT: f64 = 1.0 / 500.0;
const G: f64 = 9.81;

fn car(f: Fidelity, net_diff: bool, mu_x: f64) -> Box<dyn Solver> {
    let mut p = sdm26();
    p.steering.lag_s = 0.06;
    p.suspension.net_diff_torque = net_diff;
    let mut t = MagicFormulaTyre::sdm26();
    t.mu_x = mu_x;
    build(f, Chassis::new(p, Box::new(t), Box::new(GearedEngine::sdm26())))
}

fn rolling(mut c: Box<dyn Solver>, v: f64, gear: usize) -> Box<dyn Solver> {
    c.reset(0.0, 0.0, 0.0, v);
    c.powertrain_mut().set_gear(gear);
    c.powertrain_mut().sync_to_wheel(v / 0.2);
    c
}

/// Settle on a steady corner, freeze the steer, then step the pedals for
/// 1.5 s. Returns the path's tightening after 0.5 s (%) and the worst body
/// slip (deg).
fn upset(c: Box<dyn Solver>, v: f64, gear: usize, lat_g: f64, throttle: f64, brake: f64) -> (f64, f64) {
    let mut c = rolling(c, v, gear);
    let r = v * v / (lat_g * G);
    let pg = 28.0 / 46.0;
    let ff = c.params().wheelbase_m / r / c.params().steering.max_steer_rad;
    let n = |s: f64| (s / DT).round() as usize;
    let (mut integ, mut steer, mut sum) = (0.0, 0.0, 0.0);
    for i in 0..n(12.0) {
        let s = c.state();
        let err = s.speed() / r - s.r;
        integ = (integ + err * DT).clamp(-1.0, 1.0);
        if i < n(11.0) {
            steer = (ff + (0.4 * err + 0.8 * integ) * pg).clamp(-pg, pg);
        }
        if (n(9.0)..n(11.0)).contains(&i) {
            sum += steer * DT / 2.0;
        }
        if i == n(11.0) - 1 {
            steer = sum;
        }
        let th = (0.25 + (v - c.state().speed()) * 0.8).clamp(0.0, 1.0);
        c.step(DT, Controls { steer, throttle: th, brake: 0.0 });
    }
    let k0 = c.state().r / c.state().speed();
    let (mut k1, mut worst) = (0.0, 0.0f64);
    for i in 0..n(1.5) {
        c.step(DT, Controls { steer, throttle, brake });
        if i == n(0.5) - 1 {
            k1 = c.state().r / c.state().speed();
        }
        worst = worst.max(c.telemetry().body_slip_deg.abs());
        if c.state().speed() < 3.0 {
            break;
        }
    }
    ((k1 / k0 - 1.0) * 100.0, worst)
}

#[test]
fn both_ship_off() {
    assert!(!sdm26().suspension.net_diff_torque);
    assert_eq!(MagicFormulaTyre::sdm26().mu_x, 1.5);
}

#[test]
fn net_diff_torque_frees_the_rear_on_the_brakes_without_a_spin() {
    let run = |on| upset(car(Fidelity::DoubleTrack, on, 1.5), 16.0, 2, 1.15, 0.0, 0.25);
    let ((off, _), (on, slip)) = (run(false), run(true));
    println!("tightening {off:.1} % -> {on:.1} %, slip {slip:.1} deg");
    assert!(on > off + 10.0, "tightening {off:.1} % -> {on:.1} %");
    assert!(slip < 8.0, "it spun: {slip:.1} deg");
}

#[test]
fn net_diff_torque_leaves_the_throttle_alone() {
    let run = |on| upset(car(Fidelity::DoubleTrack, on, 1.5), 12.0, 0, 1.15, 0.5, 0.0);
    let ((off, _), (on, slip)) = (run(false), run(true));
    println!("on throttle {off:.1} % -> {on:.1} %, slip {slip:.1} deg");
    assert!((on - off).abs() < 5.0 && slip < 15.0, "{off:.1} % -> {on:.1} %, slip {slip:.1}");
}

#[test]
fn more_longitudinal_grip_carries_more_throttle_and_stops_shorter() {
    // First gear: the most it can take is 0.71 of the pedal as shipped, 0.82 at
    // 1.65. (In second both are lower, 0.61 and 0.70.)
    let slip = |mu| upset(car(Fidelity::DoubleTrack, false, mu), 12.0, 0, 1.15, 0.76, 0.0).1;
    let (off, on) = (slip(1.5), slip(1.65));
    println!("0.76 throttle at 12 m/s: slip {off:.1} -> {on:.1} deg");
    assert!(on < 15.0 && off > 15.0, "slip {off:.1} -> {on:.1} deg");
    let stop = |mu| {
        let mut c = rolling(car(Fidelity::DoubleTrack, false, mu), 25.0, 3);
        for _ in 0..3000 {
            if c.state().speed() < 0.5 {
                break;
            }
            c.step(DT, Controls { steer: 0.0, throttle: 0.0, brake: 1.0 });
        }
        c.state().x
    };
    let (a, b) = (stop(1.5), stop(1.65));
    println!("stop from 25 m/s: {a:.2} -> {b:.2} m");
    assert!(b < a - 0.5);
}

/// Everything at once, both options and a gearshift, stays finite, and a
/// respawn starts clean whatever was driven before it.
#[test]
fn a_respawn_forgets_the_last_run() {
    let drive = |c: &mut dyn Solver| {
        c.reset(0.0, 0.0, 0.0, 16.0);
        c.powertrain_mut().set_gear(2);
        c.powertrain_mut().sync_to_wheel(16.0 / 0.2);
        for i in 0..2000 {
            if i == 700 {
                c.powertrain_mut().shift_down();
            }
            let t = i as f64 * DT;
            c.step(DT, Controls { steer: 0.15 * (2.0 * PI * 0.5 * t).sin(), throttle: if i < 500 { 0.5 } else { 0.0 }, brake: if i > 600 { 0.2 } else { 0.0 } });
            let s = c.state();
            assert!([s.x, s.y, s.u, s.v, s.r].iter().all(|v| v.is_finite()));
        }
        let s = c.state();
        (s.x, s.y, s.r)
    };
    let mut c = car(Fidelity::DoubleTrack, true, 1.65);
    let first = drive(c.as_mut());
    let again = drive(c.as_mut());
    assert_eq!(first, again);
}

#[test]
fn the_bicycle_never_sees_the_diff_option() {
    let run = |on| {
        let mut c = rolling(car(Fidelity::Bicycle, on, 1.5), 16.0, 2);
        for i in 0..1500 {
            c.step(DT, Controls { steer: 0.12, throttle: if i < 500 { 0.5 } else { 0.0 }, brake: if i > 600 { 0.25 } else { 0.0 } });
        }
        let s = c.state();
        (s.x, s.y, s.psi, s.u, s.v, s.r)
    };
    assert_eq!(run(false), run(true));
}
