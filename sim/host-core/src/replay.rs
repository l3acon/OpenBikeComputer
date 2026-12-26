//! One replay frame: advance the GPX playback and hand the pass its playback clock and sensor ports.

use obc_ports::{CadenceSource, CompassSource, HeartRateSource, MotionSource, PowerSource, RideClock, Sensors};
use obc_replay::{BaroSensor, GpxPlayer, MotionTrace};

/// The starting camera for a freshly-opened map: centered on the bbox, zoomed so
/// its longitude span fills the window width. Returns `(cam_lon, cam_lat, zoom)`
/// in the [`AppState`](obc_app::AppState) convention (microdegrees, pixels-per-microdegree).
pub fn initial_camera(reader: &obc_reader::Reader, width: u32) -> (i32, i32, f32) {
    let b = reader.bbox;
    let cam_lon = (b.min_lon as i64 + b.max_lon as i64) / 2;
    let cam_lat = (b.min_lat as i64 + b.max_lat as i64) / 2;
    let span_lon = (b.max_lon as i64 - b.min_lon as i64).max(1) as f32;
    (cam_lon as i32, cam_lat as i32, width as f32 / span_lon)
}

/// The optional synthetic BLE-sensor sources (HR / power / cadence) a host can drive alongside the
/// replay. Bundled so [`replay_advance`]'s signature doesn't grow three parameters;
/// every field defaults to `None` (a plain GPX replay with no sensors — the [`Default`]).
#[derive(Default)]
pub struct ReplaySensors<'s> {
    pub hr: Option<&'s mut dyn HeartRateSource>,
    pub power: Option<&'s mut dyn PowerSource>,
    pub cadence: Option<&'s mut dyn CadenceSource>,
    /// A synthetic accelerometer trace, gated on the playback clock by [`replay_advance`].
    pub motion: Option<&'s mut MotionTrace>,
}

/// Advance the GPX replay by `dt` seconds and hand back the **playback** clock and the sensor
/// ports one DeviceCore pass reads. The millis derive from playback-time (not wall-clock), so Avg.
/// Speed isn't scaled by the replay-speed multiplier. Shared by the live hosts' frame loops and
/// `obc-sim`'s headless `--png` replay.
///
/// `sensors` carries the optional synthetic HR/power/cadence sources (SE8); pass
/// [`ReplaySensors::default()`] for a plain replay. A host feeds those sources on the same playback
/// clock **before** calling this (so a sample is stamped onto the point the pass logs).
pub fn replay_advance<'s>(
    player: &'s mut GpxPlayer,
    baro: &'s mut BaroSensor,
    compass: Option<&'s mut dyn CompassSource>,
    dt: f64,
    mut sensors: ReplaySensors<'s>,
) -> (RideClock, Sensors<'s>) {
    // The sensor handles share one lifetime `'s` so the invariant `Sensors<'a>` can bind them
    // together. The compass only matters while stationary (GPS course drops to `None`).
    player.advance(dt);
    baro.feed(player.elevation_at(player.time()), player.time());
    let now_ms = (player.time() * 1000.0) as u32;
    if let Some(motion) = sensors.motion.as_deref_mut() {
        motion.feed(now_ms);
    }
    let sensors = Sensors {
        altimeter: Some(baro),
        compass,
        hr: sensors.hr,
        power: sensors.power,
        cadence: sensors.cadence,
        motion: sensors.motion.map(|m| m as &mut dyn MotionSource),
        ..Sensors::new(player)
    };
    (RideClock(now_ms), sensors)
}

#[cfg(test)]
mod tests {
    use super::*;
    use obc_app::airtime::AirtimeStats;
    use obc_app::{App, AppState};
    use obc_ports::InputClock;
    use obc_replay::gpx::{Track, TrackPoint};
    use obc_replay::MotionTrace;

    #[test]
    fn paused_replay_keeps_the_idle_apps_position_fresh_without_starting_a_ride() {
        let mut player =
            GpxPlayer::new(Track { points: vec![TrackPoint { lat: 46_700_000, lon: 8_200_000, ele: None, t: 0.0 }] });
        let mut baro = BaroSensor::new();
        let mut app = App::new_idle(AppState::new(0, 0, 1.0));
        for second in 0..=60 {
            app.advance_animations(InputClock(second * 1_000));
            let (ride, sensors) = replay_advance(&mut player, &mut baro, None, 1.0, ReplaySensors::default());
            assert_eq!(ride.0, 0);
            app.tick(ride, sensors, None);
            let fix = app.fresh_position().expect("paused receiver remains current on the UI clock");
            assert_eq!((fix.lat, fix.lon), (46_700_000, 8_200_000));
            assert!(!app.recording());
            assert!(app.active_route_index().is_none());
        }
        // A receiver which stops supplying fixes must still expire normally.
        app.advance_animations(InputClock(120_000));
        assert!(app.fresh_position().is_none());
    }

    #[test]
    fn a_motion_trace_on_the_replay_clock_drives_the_rides_jump_ledger() {
        let mut player = GpxPlayer::new(Track {
            points: vec![
                TrackPoint { lat: 46_700_000, lon: 8_200_000, ele: None, t: 0.0 },
                TrackPoint { lat: 46_700_100, lon: 8_200_000, ele: None, t: 2.0 },
            ],
        });
        player.play();
        let mut baro = BaroSensor::new();
        let mut motion = MotionTrace::jumps(&[(100, 500), (900, 400)]);
        let mut app = App::new(AppState::new(0, 0, 1.0));
        for _ in 0..20 {
            let (ride, sensors) = replay_advance(
                &mut player,
                &mut baro,
                None,
                0.1,
                ReplaySensors { motion: Some(&mut motion), ..Default::default() },
            );
            app.tick(ride, sensors, None);
        }
        assert_eq!(app.recorder.airtime(), AirtimeStats { jumps: 2, total_ms: 900, max_ms: 500 });
    }
    /// A straight 30 s climb followed by a 15 s descent, sampled every second. At ~2.8 m/s with a
    /// steady 1 m/s rise it is what a chairlift looks like to the barometer and GPS.
    fn lift_track() -> Track {
        let points = (0..=45)
            .map(|t| {
                let (lat, ele) = if t <= 30 {
                    (46_700_000 + 25 * t, 100.0 + t as f32)
                } else {
                    (46_700_000 + 25 * t, 130.0 - (t - 30) as f32)
                };
                TrackPoint { lat, lon: 8_200_000, ele: Some(ele), t: t as f64 }
            })
            .collect();
        Track { points }
    }

    fn replay_lift(park_mode: bool) -> App {
        let mut player = GpxPlayer::new(lift_track());
        player.play();
        let mut baro = BaroSensor::new();
        let mut app = App::new(AppState::new(0, 0, 1.0));
        app.set_settings(obc_app::Settings { park_mode, ..obc_app::Settings::default() });
        for _ in 0..90 {
            let (ride, sensors) = replay_advance(&mut player, &mut baro, None, 0.5, ReplaySensors::default());
            app.tick(ride, sensors, None);
        }
        app
    }

    #[test]
    fn park_mode_keeps_a_lifts_ascent_out_of_the_rides_climb() {
        let parked = replay_lift(true);
        assert_eq!(parked.recorder.climb_m(), 0.0, "the lift's climb is excluded");
        assert!(!parked.recorder.lift_active(), "the descent ended the lift");
        let normal = replay_lift(false);
        assert!(normal.recorder.climb_m() > 20.0, "without park mode the same track climbs");
        assert_eq!(parked.recorder.climb_m(), 0.0, "and park mode is what made the difference");
    }
}
