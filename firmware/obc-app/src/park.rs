//! Park mode: hide lift-served ascent from the ride's climbed total.
//!
//! At a bike park the lifts do the climbing. This module decides when a rider is on one, from the
//! sensors the device already has: the barometer shows a sustained ascent, GPS shows the steady
//! speed and straight course of a lift, and a fresh cadence or power reading vetoes the guess when
//! the rider is clearly pedalling. Nothing here alters the barometric climb stream itself — the
//! recorder keeps integrating every sample and subtracts the part a lift is credited with, so
//! descent, the elevation profile and ordinary pedalled climbs are unchanged.
//!
//! A lift begins provisionally: if the pattern breaks before [`CONFIRM_MS`] or
//! [`CONFIRM_GAIN_M`] it is cleared and its ascent is handed back to the rider. Once confirmed it
//! ends at the top (a descent, pedalling, or a flat run while moving) and stays excluded. The
//! rider can override either decision; clearing a lift restores that lift's ascent until a descent
//! re-arms automatic detection.
//!
//! Every threshold here is an initial value chosen for bench work, not a measured constant.

use obc_map_scene::ground_dist_m;

/// Longest gap between GPS fixes a lift candidate spans; a dropout starts fresh.
const GAP_MS: u32 = 5_000;
/// A single fix-to-fix rise that starts a provisional lift, metres.
const RISE_START_M: f32 = 0.25;
/// How long the pattern must hold before it is a confirmed lift, ms.
const CONFIRM_MS: u32 = 20_000;
/// How much the barometer must have gained by confirmation, metres.
const CONFIRM_GAIN_M: f32 = 6.0;
/// Lift speed band, m/s: faster than a walking push, slower than a fast descent.
const SPEED_MIN_MPS: f32 = 1.5;
/// Upper end of the lift speed band, m/s.
const SPEED_MAX_MPS: f32 = 8.0;
/// Path length before course straightness is judged, metres (keeps GPS jitter out).
const STRAIGHT_MIN_PATH_M: f32 = 20.0;
/// Net displacement over path: below this the rider is turning, not riding a lift.
const STRAIGHTNESS_MIN: f32 = 0.8;
/// An altitude drop this far below the lift's peak ends it, metres.
const DROP_M: f32 = 2.5;
/// A lift that shows no new height for this long while moving has ended, ms.
const FLAT_EXIT_MS: u32 = 30_000;
/// Below this ground speed the lift may simply be stopped; it does not time out, m/s.
const MOVING_MIN_MPS: f32 = 0.8;
/// Cadence above this (rpm) with a fresh reading means the rider is pedalling.
const PEDAL_CADENCE_RPM: u8 = 10;
/// Power above this (W) with a fresh reading means the rider is pedalling.
const PEDAL_POWER_W: u16 = 30;

/// One GPS-rate observation the detector consumes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LiftSample {
    pub t_ms: u32,
    /// Barometric altitude, metres.
    pub alt_m: f32,
    pub lat: i32,
    pub lon: i32,
    /// Ground speed from this fix, m/s.
    pub speed_mps: f32,
    /// `Some(true)` when a fresh cadence/power reading says the rider is pedalling, `Some(false)`
    /// when a sensor is reporting but says otherwise, `None` when no sensor is reporting.
    pub pedalling: Option<bool>,
}

/// What one observation did to the lift state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LiftEvent {
    None,
    /// A provisional or manually marked lift began; its ascent should stop counting.
    LiftStarted,
    /// A confirmed or manually marked lift ended normally; its ascent stays excluded.
    LiftEnded,
    /// A provisional lift failed, or the rider cleared one; its ascent counts again.
    LiftCleared,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    Ground,
    Lift,
}

/// The barometric + GPS lift state machine.
#[derive(Debug, Clone, Copy)]
pub struct LiftDetector {
    phase: Phase,
    /// The rider marked the current lift; no automatic confirmation is needed.
    manual: bool,
    /// The lift passed the confirmation window.
    confirmed: bool,
    /// After the rider clears a lift, automatic detection waits for a descent to re-arm.
    blocked: bool,
    has_prev: bool,
    prev_t_ms: u32,
    prev_lat: i32,
    prev_lon: i32,
    prev_alt_m: f32,
    start_t_ms: u32,
    start_lat: i32,
    start_lon: i32,
    start_alt_m: f32,
    peak_alt_m: f32,
    path_m: f32,
    last_rise_ms: u32,
    block_peak_alt_m: f32,
}

impl LiftDetector {
    pub const fn new() -> Self {
        LiftDetector {
            phase: Phase::Ground,
            manual: false,
            confirmed: false,
            blocked: false,
            has_prev: false,
            prev_t_ms: 0,
            prev_lat: 0,
            prev_lon: 0,
            prev_alt_m: 0.0,
            start_t_ms: 0,
            start_lat: 0,
            start_lon: 0,
            start_alt_m: 0.0,
            peak_alt_m: 0.0,
            path_m: 0.0,
            last_rise_ms: 0,
            block_peak_alt_m: 0.0,
        }
    }

    /// Whether a lift is currently excluding its ascent.
    #[inline]
    pub fn active(&self) -> bool {
        self.phase == Phase::Lift
    }

    /// Forget every observation (a new ride, or park mode switched off).
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Rider override: mark a lift now, or clear the active one. Returns the resulting event.
    ///
    /// Marking from the ground starts a manual lift. Clearing any lift sets the event to
    /// [`LiftCleared`] and blocks automatic detection until the rider descends again.
    pub fn toggle(&mut self) -> LiftEvent {
        if !self.has_prev {
            return LiftEvent::None;
        }
        match self.phase {
            Phase::Ground => {
                self.phase = Phase::Lift;
                self.manual = true;
                self.confirmed = true;
                self.blocked = false;
                self.start_t_ms = self.prev_t_ms;
                self.start_lat = self.prev_lat;
                self.start_lon = self.prev_lon;
                self.start_alt_m = self.prev_alt_m;
                self.peak_alt_m = self.prev_alt_m;
                self.path_m = 0.0;
                self.last_rise_ms = self.prev_t_ms;
                LiftEvent::LiftStarted
            }
            Phase::Lift => {
                let peak = self.peak_alt_m.max(self.prev_alt_m);
                self.phase = Phase::Ground;
                self.manual = false;
                self.confirmed = false;
                self.blocked = true;
                self.block_peak_alt_m = peak;
                LiftEvent::LiftCleared
            }
        }
    }

    /// Take one GPS-rate sample and report a lift transition, if any.
    pub fn observe(&mut self, s: LiftSample) -> LiftEvent {
        if !s.alt_m.is_finite() || !s.speed_mps.is_finite() {
            return LiftEvent::None;
        }
        if !self.has_prev {
            self.has_prev = true;
            self.remember(s);
            return LiftEvent::None;
        }
        let dt_ms = s.t_ms.wrapping_sub(self.prev_t_ms);
        if dt_ms == 0 {
            self.remember(s);
            return LiftEvent::None;
        }
        let event = if dt_ms > GAP_MS {
            self.observe_gap(s)
        } else {
            let dt_s = dt_ms as f32 / 1000.0;
            let step_m = ground_dist_m((self.prev_lon, self.prev_lat), (s.lon, s.lat));
            let speed = if s.speed_mps > 0.0 { s.speed_mps } else { step_m / dt_s };
            match self.phase {
                Phase::Ground => self.observe_ground(s, step_m, speed),
                Phase::Lift => self.observe_lift(s, step_m, speed),
            }
        };
        self.remember(s);
        event
    }

    fn remember(&mut self, s: LiftSample) {
        self.prev_t_ms = s.t_ms;
        self.prev_lat = s.lat;
        self.prev_lon = s.lon;
        self.prev_alt_m = s.alt_m;
    }

    /// A GPS gap is not evidence: an active lift keeps its state, a ground rider just re-anchors.
    fn observe_gap(&mut self, s: LiftSample) -> LiftEvent {
        if self.phase == Phase::Lift && s.alt_m > self.peak_alt_m {
            self.peak_alt_m = s.alt_m;
            self.last_rise_ms = s.t_ms;
        }
        LiftEvent::None
    }

    fn observe_ground(&mut self, s: LiftSample, step_m: f32, speed: f32) -> LiftEvent {
        if self.blocked {
            if s.alt_m > self.block_peak_alt_m {
                self.block_peak_alt_m = s.alt_m;
            }
            if s.alt_m <= self.block_peak_alt_m - DROP_M {
                self.blocked = false;
            }
            return LiftEvent::None;
        }
        let pedalling = s.pedalling == Some(true);
        if pedalling || speed < SPEED_MIN_MPS || speed > SPEED_MAX_MPS {
            return LiftEvent::None;
        }
        if s.alt_m - self.prev_alt_m >= RISE_START_M {
            self.phase = Phase::Lift;
            self.manual = false;
            self.confirmed = false;
            self.start_t_ms = self.prev_t_ms;
            self.start_lat = self.prev_lat;
            self.start_lon = self.prev_lon;
            self.start_alt_m = self.prev_alt_m;
            self.peak_alt_m = s.alt_m;
            self.path_m = step_m;
            self.last_rise_ms = s.t_ms;
            return LiftEvent::LiftStarted;
        }
        LiftEvent::None
    }

    fn observe_lift(&mut self, s: LiftSample, step_m: f32, speed: f32) -> LiftEvent {
        let pedalling = s.pedalling == Some(true);
        let provisional = !self.confirmed && !self.manual;

        if provisional {
            self.path_m += step_m;
            let falling = s.alt_m < self.peak_alt_m - DROP_M;
            let straightness_bad = self.path_m >= STRAIGHT_MIN_PATH_M && {
                let net = ground_dist_m((self.start_lon, self.start_lat), (s.lon, s.lat));
                net < STRAIGHTNESS_MIN * self.path_m
            };
            let out_of_band = !(SPEED_MIN_MPS..=SPEED_MAX_MPS).contains(&speed);
            let flat = s.t_ms.wrapping_sub(self.last_rise_ms) > FLAT_EXIT_MS && speed > MOVING_MIN_MPS;
            if pedalling || falling || straightness_bad || out_of_band || flat {
                self.phase = Phase::Ground;
                self.manual = false;
                self.confirmed = false;
                return LiftEvent::LiftCleared;
            }
            if s.alt_m > self.peak_alt_m {
                self.peak_alt_m = s.alt_m;
                self.last_rise_ms = s.t_ms;
            }
            let elapsed = s.t_ms.wrapping_sub(self.start_t_ms);
            let gain = self.peak_alt_m - self.start_alt_m;
            if elapsed >= CONFIRM_MS && gain >= CONFIRM_GAIN_M {
                self.confirmed = true;
            }
            return LiftEvent::None;
        }

        // Confirmed or manually marked: a descent, pedalling, or a long flat run at the top ends it.
        let falling = s.alt_m < self.peak_alt_m - DROP_M;
        let flat = s.t_ms.wrapping_sub(self.last_rise_ms) > FLAT_EXIT_MS && speed > MOVING_MIN_MPS;
        if falling || pedalling || flat {
            self.phase = Phase::Ground;
            self.manual = false;
            self.confirmed = false;
            return LiftEvent::LiftEnded;
        }
        if s.alt_m > self.peak_alt_m {
            self.peak_alt_m = s.alt_m;
            self.last_rise_ms = s.t_ms;
        }
        LiftEvent::None
    }
}

impl Default for LiftDetector {
    fn default() -> Self {
        Self::new()
    }
}

/// Whether a fresh cadence or power reading says the rider is pedalling.
pub fn pedalling(cadence_rpm: Option<u8>, power_w: Option<u16>) -> Option<bool> {
    match (cadence_rpm, power_w) {
        (Some(rpm), _) if rpm > PEDAL_CADENCE_RPM => Some(true),
        (_, Some(w)) if w > PEDAL_POWER_W => Some(true),
        (Some(_), _) | (_, Some(_)) => Some(false),
        (None, None) => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LON: i32 = 8_541_000;
    const BASE_LAT: i32 = 46_700_000;
    /// ~5 m north per step, inside the lift speed band.
    const STEP_UD: i32 = 45;

    fn sample(t_s: u32, lat_ud: i32, alt_m: f32, pedalling: Option<bool>) -> LiftSample {
        LiftSample { t_ms: t_s * 1000, alt_m, lat: BASE_LAT + lat_ud, lon: LON, speed_mps: 5.0, pedalling }
    }

    fn feed(d: &mut LiftDetector, samples: &[LiftSample]) -> Vec<(u32, LiftEvent)> {
        samples
            .iter()
            .map(|&s| {
                let e = d.observe(s);
                (s.t_ms / 1000, e)
            })
            .filter(|(_, e)| *e != LiftEvent::None)
            .collect()
    }

    #[test]
    fn a_straight_sustained_ascent_starts_then_confirms_and_ends_on_descent() {
        let mut d = LiftDetector::new();
        let mut samples = vec![sample(0, 0, 100.0, None)];
        for t in 1..=30 {
            samples.push(sample(t, STEP_UD * t as i32, 100.0 + t as f32, None));
        }
        // 30 s at 1 m/s: start at t=1, confirmed at the 20 s mark, still on the lift.
        let events = feed(&mut d, &samples);
        assert_eq!(events, [(1, LiftEvent::LiftStarted)]);
        assert!(d.active());
        for t in 31..=40 {
            let s = sample(t, STEP_UD * t as i32, 130.0 - (t - 30) as f32 * 1.0, None);
            let e = d.observe(s);
            if t == 33 {
                assert_eq!(e, LiftEvent::LiftEnded, "a 3 m drop ends the lift");
            }
        }
        assert!(!d.active());
    }

    #[test]
    fn pedalling_with_a_sensor_never_starts_a_lift() {
        let mut d = LiftDetector::new();
        let mut samples = vec![sample(0, 0, 100.0, Some(false))];
        for t in 1..=40 {
            samples.push(sample(t, STEP_UD * t as i32, 100.0 + t as f32, Some(true)));
        }
        assert!(feed(&mut d, &samples).is_empty());
        assert!(!d.active());
        assert_eq!(pedalling(Some(80), None), Some(true));
        assert_eq!(pedalling(None, Some(150)), Some(true));
        assert_eq!(pedalling(Some(0), Some(0)), Some(false));
        assert_eq!(pedalling(None, None), None);
    }

    #[test]
    fn a_turning_climb_clears_the_provisional_lift() {
        let mut d = LiftDetector::new();
        let mut d_samples = vec![sample(0, 0, 100.0, None)];
        for t in 1..=20 {
            // Zig-zag: path stays long while net displacement collapses.
            let zig = if t % 2 == 0 { 0 } else { 200 };
            d_samples.push(LiftSample {
                t_ms: t * 1000,
                alt_m: 100.0 + t as f32,
                lat: BASE_LAT + zig,
                lon: LON,
                speed_mps: 5.0,
                pedalling: None,
            });
        }
        let events = feed(&mut d, &d_samples);
        assert_eq!(events.first(), Some(&(1, LiftEvent::LiftStarted)));
        assert_eq!(events.last(), Some(&(20, LiftEvent::LiftCleared)), "turning fails the straightness gate");
        assert!(!d.active());
    }

    #[test]
    fn a_slow_push_and_a_fast_descent_do_not_start_a_lift() {
        for speed in [1.0_f32, 9.0] {
            let mut d = LiftDetector::new();
            let mut samples = vec![sample(0, 0, 100.0, None)];
            for t in 1..=20 {
                let mut s = sample(t, STEP_UD * t as i32, 100.0 + t as f32 * 0.5, None);
                s.speed_mps = speed;
                samples.push(s);
            }
            assert!(feed(&mut d, &samples).is_empty(), "speed {speed} is outside the lift band");
        }
    }

    #[test]
    fn a_mid_ride_stop_keeps_the_confirmed_lift() {
        let mut d = LiftDetector::new();
        let mut samples = vec![sample(0, 0, 100.0, None)];
        for t in 1..=25 {
            samples.push(sample(t, STEP_UD * t as i32, 100.0 + t as f32, None));
        }
        feed(&mut d, &samples);
        // Stopped on the cable for 8 s: same position, same height.
        for t in 26..=33 {
            let mut s = sample(t, STEP_UD * 25, 125.0, None);
            s.speed_mps = 0.0;
            assert_eq!(d.observe(s), LiftEvent::None, "a stopped lift is still a lift");
        }
        assert!(d.active());
    }

    #[test]
    fn a_flat_run_at_the_top_ends_a_confirmed_lift() {
        let mut d = LiftDetector::new();
        let mut samples = vec![sample(0, 0, 100.0, None)];
        for t in 1..=25 {
            samples.push(sample(t, STEP_UD * t as i32, 100.0 + t as f32, None));
        }
        feed(&mut d, &samples);
        let mut ended = None;
        for t in 26..=70 {
            let s = sample(t, STEP_UD * t as i32, 125.0, None);
            let e = d.observe(s);
            if e != LiftEvent::None {
                ended = Some((t, e));
            }
        }
        assert_eq!(ended, Some((56, LiftEvent::LiftEnded)), "31 s after the last rise");
        assert!(!d.active());
    }

    #[test]
    fn a_manual_toggle_starts_and_clears_a_lift_then_waits_for_a_descent() {
        let mut d = LiftDetector::new();
        feed(&mut d, &[sample(0, 0, 100.0, None)]);
        assert_eq!(d.toggle(), LiftEvent::LiftStarted);
        assert!(d.active());
        for t in 1..=10 {
            assert_eq!(d.observe(sample(t, STEP_UD * t as i32, 100.0 + t as f32, None)), LiftEvent::None);
        }
        assert_eq!(d.toggle(), LiftEvent::LiftCleared);
        assert!(!d.active());
        // Still ascending: a cleared lift must not immediately auto-start again.
        for t in 11..=35 {
            assert_eq!(d.observe(sample(t, STEP_UD * t as i32, 100.0 + t as f32, None)), LiftEvent::None);
        }
        // Descending re-arms the detector.
        for t in 36..=40 {
            d.observe(sample(t, STEP_UD * t as i32, 135.0 - (t - 35) as f32, None));
        }
        let mut started = false;
        for t in 41..=45 {
            let e = d.observe(sample(t, STEP_UD * t as i32, 134.0 + (t - 40) as f32, None));
            started |= e == LiftEvent::LiftStarted;
        }
        assert!(started, "a new ascent after the descent starts a fresh candidate");
    }

    #[test]
    fn a_provisional_lift_restores_when_pedalling_starts() {
        let mut d = LiftDetector::new();
        feed(&mut d, &[sample(0, 0, 100.0, Some(false))]);
        let mut events = Vec::new();
        for t in 1..=10 {
            events.push(d.observe(sample(t, STEP_UD * t as i32, 100.0 + t as f32, Some(false))));
        }
        assert!(events.contains(&LiftEvent::LiftStarted));
        events.clear();
        for t in 11..=15 {
            events.push(d.observe(sample(t, STEP_UD * t as i32, 100.0 + t as f32, Some(true))));
        }
        assert!(events.contains(&LiftEvent::LiftCleared), "pedalling before confirmation clears it");
        assert!(!d.active());
    }
}
