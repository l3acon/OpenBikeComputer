//! Synthetic accelerometer — the simulator's stand-in for the board's motion sensor.
//!
//! [`MotionTrace`] carries a trace of [`MotionSample`]s on the replay clock and implements
//! [`MotionSource`], so the shared app drains it exactly as it would a real accelerometer. The host
//! advances the trace with [`feed`](MotionTrace::feed) on the playback clock; samples only become
//! available when playback reaches them, so a headless replay and a live window count the same
//! jumps. [`jumps`](MotionTrace::jumps) builds a deterministic trace for a test or a fixture.

use obc_ports::{MotionSample, MotionSource};

/// Trace sample spacing in milliseconds (100 Hz), finer than the GPS fix cadence.
pub const SAMPLE_MS: u32 = 10;
const REST_MG: u16 = 1_000;
const FREE_FALL_MG: u16 = 100;
const LANDING_MG: u16 = 2_000;

const fn sample(t_ms: u32, accel_mg: u16) -> MotionSample {
    MotionSample { accel_mg, t_ms }
}

/// A time-gated accelerometer trace.
#[derive(Debug, Default)]
pub struct MotionTrace {
    samples: Vec<MotionSample>,
    next: usize,
    now_ms: u32,
}

impl MotionTrace {
    pub fn new(mut samples: Vec<MotionSample>) -> Self {
        samples.sort_by_key(|s| s.t_ms);
        MotionTrace { samples, next: 0, now_ms: 0 }
    }

    /// Parse `t_ms accel_mg` lines. Blank lines and `#` comments are ignored.
    pub fn parse(text: &str) -> Result<Self, String> {
        let mut samples = Vec::new();
        for (index, line) in text.lines().enumerate() {
            let line = line.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let mut fields = line.split_whitespace();
            let (t, accel) = (fields.next().unwrap_or(""), fields.next().unwrap_or(""));
            if fields.next().is_some() || t.is_empty() || accel.is_empty() {
                return Err(format!("line {}: expected t_ms accel_mg", index + 1));
            }
            let t_ms = t.parse().map_err(|_| format!("line {}: bad t_ms", index + 1))?;
            let accel_mg = accel.parse().map_err(|_| format!("line {}: bad accel_mg", index + 1))?;
            samples.push(sample(t_ms, accel_mg));
        }
        Ok(Self::new(samples))
    }

    pub fn load(path: &std::path::Path) -> Result<Self, String> {
        let text = std::fs::read_to_string(path).map_err(|error| format!("cannot read {}: {error}", path.display()))?;
        Self::parse(&text)
    }

    /// Build a trace of clean flights: rest before the takeoff, free fall through the flight, an
    /// impact on landing and rest after it. Each pair is `(start_ms, duration_ms)`.
    pub fn jumps(flights: &[(u32, u32)]) -> Self {
        let mut samples = Vec::new();
        for &(start, duration) in flights {
            if start >= SAMPLE_MS {
                samples.push(sample(start - SAMPLE_MS, REST_MG));
            }
            samples.push(sample(start, FREE_FALL_MG));
            let mut t = start + SAMPLE_MS;
            while t < start + duration {
                samples.push(sample(t, FREE_FALL_MG));
                t += SAMPLE_MS;
            }
            let landing = start + duration;
            samples.push(sample(landing, LANDING_MG));
            samples.push(sample(landing + SAMPLE_MS, REST_MG));
        }
        Self::new(samples)
    }

    /// Advance the replay clock. Samples at or before `t_ms` can now be drained.
    pub fn feed(&mut self, t_ms: u32) {
        self.now_ms = t_ms;
    }

    /// The samples that are still waiting to be drained.
    pub fn remaining(&self) -> &[MotionSample] {
        &self.samples[self.next..]
    }

    /// Whether the trace carries no samples at all, so a host can skip the readout.
    pub fn is_empty(&self) -> bool {
        self.samples.is_empty()
    }
}

impl MotionSource for MotionTrace {
    fn poll(&mut self) -> Option<MotionSample> {
        let next = *self.samples.get(self.next)?;
        if next.t_ms > self.now_ms {
            return None;
        }
        self.next += 1;
        Some(next)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn drain(trace: &mut MotionTrace) -> Vec<MotionSample> {
        let mut out = Vec::new();
        while let Some(s) = trace.poll() {
            out.push(s);
        }
        out
    }

    #[test]
    fn a_sample_waits_for_the_playback_clock() {
        let mut trace = MotionTrace::jumps(&[(100, 500)]);
        trace.feed(89);
        assert!(drain(&mut trace).is_empty());
        trace.feed(100);
        assert_eq!(drain(&mut trace), [sample(90, REST_MG), sample(100, FREE_FALL_MG)]);
    }

    #[test]
    fn a_flight_is_free_fall_then_an_impact() {
        let mut trace = MotionTrace::jumps(&[(100, 500)]);
        trace.feed(610);
        let samples = drain(&mut trace);
        assert_eq!(samples.first(), Some(&sample(90, REST_MG)));
        assert_eq!(samples.last(), Some(&sample(610, REST_MG)));
        assert_eq!(samples.iter().filter(|s| s.accel_mg == FREE_FALL_MG).count(), 50);
        assert_eq!(samples.iter().filter(|s| s.accel_mg == LANDING_MG).count(), 1);
        assert!(trace.remaining().is_empty());
    }

    #[test]
    fn samples_from_a_new_trace_are_in_time_order() {
        let trace = MotionTrace::new(vec![sample(300, REST_MG), sample(100, FREE_FALL_MG)]);
        assert_eq!(trace.remaining(), [sample(100, FREE_FALL_MG), sample(300, REST_MG)]);
    }

    #[test]
    fn a_trace_file_skips_comments_and_reports_a_bad_line() {
        let trace = MotionTrace::parse("# a jump\n\n0 1000\n100 100\n").unwrap();
        assert_eq!(trace.remaining(), [sample(0, REST_MG), sample(100, FREE_FALL_MG)]);
        assert!(MotionTrace::parse("0 1000\n10 nope\n").unwrap_err().contains("line 2"));
        assert!(MotionTrace::parse("0 1000 7\n").is_err());
    }
}
