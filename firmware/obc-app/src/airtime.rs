//! Air time: count the jumps of a ride from the accelerometer magnitude.
//!
//! [`Airtime`] is a two-state detector over [`MotionSample`]. A sample near zero g means the bike
//! and rider are in free fall; an impact ends the flight. Riding over roots also unloads the bike,
//! so a flight shorter than [`MIN_AIRTIME_MS`] is not a jump. The recorder owns one detector per
//! ride, and every consumer reads the same [`AirtimeStats`].

use obc_ports::MotionSample;

/// Below this share of one g, gravity no longer holds the bike on the ground.
const TAKEOFF_MG: u16 = 400;
/// An impact this large ends a flight.
const LANDING_MG: u16 = 1_500;
/// A root or a pothole unloads the bike for less than this, so it is not a jump.
const MIN_AIRTIME_MS: u32 = 300;
/// A flight with no impact is a lost sample stream, not a ten-second jump.
const MAX_AIRTIME_MS: u32 = 10_000;

/// One completed flight, on the ride/sample clock.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Jump {
    pub start_ms: u32,
    pub duration_ms: u32,
}

/// The ride's jump ledger.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct AirtimeStats {
    pub jumps: u16,
    pub total_ms: u32,
    pub max_ms: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    Grounded,
    Airborne,
}

#[derive(Debug, Clone, Copy)]
pub struct Airtime {
    phase: Phase,
    start_ms: u32,
    stats: AirtimeStats,
}

impl Airtime {
    pub const fn new() -> Self {
        Airtime { phase: Phase::Grounded, start_ms: 0, stats: AirtimeStats { jumps: 0, total_ms: 0, max_ms: 0 } }
    }

    /// Take one sample and return the jump its landing completed, if any.
    pub fn push(&mut self, sample: MotionSample) -> Option<Jump> {
        match self.phase {
            Phase::Grounded => {
                if sample.accel_mg < TAKEOFF_MG {
                    self.phase = Phase::Airborne;
                    self.start_ms = sample.t_ms;
                }
                None
            }
            Phase::Airborne => {
                // The ride clock is u32 milliseconds and wraps; a flight never approaches the wrap.
                let air_ms = sample.t_ms.wrapping_sub(self.start_ms);
                if air_ms >= MAX_AIRTIME_MS {
                    self.phase = Phase::Grounded;
                    return None;
                }
                if sample.accel_mg < LANDING_MG {
                    return None;
                }
                self.phase = Phase::Grounded;
                if air_ms < MIN_AIRTIME_MS {
                    return None;
                }
                self.stats.jumps = self.stats.jumps.saturating_add(1);
                self.stats.total_ms = self.stats.total_ms.saturating_add(air_ms);
                self.stats.max_ms = self.stats.max_ms.max(air_ms);
                Some(Jump { start_ms: self.start_ms, duration_ms: air_ms })
            }
        }
    }

    pub fn stats(&self) -> AirtimeStats {
        self.stats
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }
}

impl Default for Airtime {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A synthetic accelerometer trace: `(t_ms, accel_mg)` pairs.
    fn feed(samples: &[(u32, u16)]) -> (Vec<Jump>, AirtimeStats) {
        let mut air = Airtime::new();
        let jumps: Vec<Jump> =
            samples.iter().filter_map(|&(t_ms, accel_mg)| air.push(MotionSample { accel_mg, t_ms })).collect();
        (jumps, air.stats())
    }

    #[test]
    fn a_flight_counts_once_with_its_air_time() {
        let (jumps, stats) = feed(&[(0, 1_000), (100, 120), (300, 90), (600, 2_200), (700, 1_000)]);
        assert_eq!(jumps, [Jump { start_ms: 100, duration_ms: 500 }]);
        assert_eq!(stats, AirtimeStats { jumps: 1, total_ms: 500, max_ms: 500 });
    }

    #[test]
    fn roots_are_not_jumps() {
        let (jumps, stats) = feed(&[(0, 1_000), (100, 200), (250, 1_800), (300, 1_000)]);
        assert!(jumps.is_empty());
        assert_eq!(stats, AirtimeStats::default());
    }

    #[test]
    fn a_hard_impact_alone_never_starts_a_flight() {
        let (jumps, stats) = feed(&[(0, 2_500), (50, 3_000), (100, 1_000)]);
        assert!(jumps.is_empty());
        assert_eq!(stats, AirtimeStats::default());
    }

    #[test]
    fn flights_accumulate_and_the_ledger_keeps_the_longest() {
        let (jumps, stats) =
            feed(&[(0, 1_000), (100, 100), (500, 2_000), (600, 1_000), (700, 100), (1_600, 2_000), (1_700, 1_000)]);
        assert_eq!(jumps, [Jump { start_ms: 100, duration_ms: 400 }, Jump { start_ms: 700, duration_ms: 900 },]);
        assert_eq!(stats, AirtimeStats { jumps: 2, total_ms: 1_300, max_ms: 900 });
    }

    #[test]
    fn a_lost_sample_stream_lands_without_a_jump() {
        let (jumps, stats) = feed(&[(0, 1_000), (100, 100), (100 + MAX_AIRTIME_MS, 100)]);
        assert!(jumps.is_empty());
        assert_eq!(stats, AirtimeStats::default());
    }

    #[test]
    fn a_flight_across_the_clock_wrap_keeps_its_duration() {
        let start = u32::MAX - 100;
        let (jumps, stats) = feed(&[(start - 100, 1_000), (start, 100), (300, 2_000)]);
        assert_eq!(jumps, [Jump { start_ms: start, duration_ms: 401 }]);
        assert_eq!(stats, AirtimeStats { jumps: 1, total_ms: 401, max_ms: 401 });
    }

    #[test]
    fn reset_clears_the_ledger_and_an_open_flight() {
        let mut air = Airtime::new();
        air.push(MotionSample { accel_mg: 100, t_ms: 0 });
        air.push(MotionSample { accel_mg: 2_000, t_ms: 500 });
        air.push(MotionSample { accel_mg: 100, t_ms: 600 });
        air.reset();
        assert_eq!(air.stats(), AirtimeStats::default());
        assert_eq!(air.push(MotionSample { accel_mg: 2_000, t_ms: 700 }), None);
        assert_eq!(air.stats(), AirtimeStats::default());
    }
}
