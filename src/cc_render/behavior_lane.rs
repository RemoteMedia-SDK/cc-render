//! The behavior lane: queued ELLSA motion for the face (openspec: add-ellsa-behavior-face).
//!
//! `blendshapes_block` envelopes ([`BlendshapeBlock`]) enter here, never the speech queues. Each
//! render tick [`BehaviorLane::tick`] picks at most one frame to show:
//!
//! - **Wall frames** play one per tick in arrival order. A block arriving at an empty lane shows
//!   its first frame on the next tick plus an adaptive preroll: the smallest delay (in ticks, up
//!   to `max_preroll_ms`) that would have kept underrun ticks at or below `underrun_target` over
//!   the recent arrivals, found by replaying those arrivals for each candidate preroll. Producer
//!   timestamps never schedule wall frames. When the lane holds more than preroll + one block,
//!   the oldest frames are skipped down to that bound (catch-up). When it runs dry, the last frame
//!   holds and eases to neutral over `release_ms`.
//! - **Speech frames** are released on the speech content clock of their `speech_epoch`, by the
//!   Audio2Face rule: frame *i* is due once the played content time reaches
//!   `content_start_ms + i·1000/fps`. A tick shows the newest frame that became due since the
//!   previous tick; older ones (and frames that were already due when they arrived) are dropped
//!   and counted as late. While a speech segment plays, its frames take precedence over wall
//!   frames, which keep advancing hidden. A speech block replaces every queued frame of its
//!   epoch due at or after its `content_start_ms` (a recomputed look-ahead window), counted as
//!   superseded.
//! - **Barge-in** ([`BehaviorLane::barge`]) removes every frame of an older epoch at once.
//!
//! The lane only yields an ARKit-52 frame; the region gate
//! ([`super::behavior_gate::BehaviorGate`]) and the composition with the idle face happen in the
//! node. With no behavior input ever received the lane yields nothing and costs nothing.
//!
//! Telemetry ([`LaneStats`]): per displayed frame the reaction latency (display wall time minus
//! the frame's source time, both Unix ms), the lane wait (wall frames) and the lead/lateness
//! against the content clock (speech frames); per block the transport and post-window compute
//! times; and the preroll, skip, underrun, late and rejection counters.

use std::collections::{BTreeMap, VecDeque};
use std::path::PathBuf;
use std::time::{Duration, Instant};

use crate::arkit::{BlendshapeBlock, BlockClock, ARKIT_52};

pub type Weights = [f32; ARKIT_52];

/// The node's `behavior_lane` params.
#[derive(Debug, Clone, PartialEq, serde::Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct LaneParams {
    /// A gate table replacing the shipped `behavior_gate.json`.
    pub gate_path: Option<PathBuf>,
    /// Underrun ticks per played frame the adaptive preroll aims for (default 2 %).
    pub underrun_target: f32,
    /// Upper bound of the adaptive preroll (default 100 ms).
    pub max_preroll_ms: u32,
    /// How long the last frame takes to ease to neutral after the lane runs dry (default 300 ms).
    pub release_ms: u32,
    /// Catch-up keeps at least this many queued wall frames beyond the preroll (default 24, one
    /// ELLSA window). A producer that emits each window progressively, in blocks of a few frames
    /// sent within ~100 ms of each other, must not have the rest of its window skipped.
    pub catch_up_frames: u32,
}

impl Default for LaneParams {
    fn default() -> Self {
        Self { gate_path: None, underrun_target: 0.02, max_preroll_ms: 100, release_ms: 300, catch_up_frames: 24 }
    }
}

/// The speech content clock as the renderer plays it, for one tick or one arrival.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpeechClock {
    /// The renderer's current `speech_epoch`.
    pub epoch: u64,
    /// Milliseconds of this epoch's speech played so far.
    pub content_ms: f64,
    /// Speech audio plays on this tick: only then do speech frames fall due.
    pub running: bool,
}

/// Arrivals the preroll estimate replays: those of the last 20 s, at most this many.
const ARRIVAL_WINDOW: usize = 512;
const ARRIVAL_WINDOW_S: u64 = 20;
/// Queue bounds (60 s at 30 fps): a flood can't grow the lane without limit.
const QUEUE_CAP: usize = 1800;
/// Content-time comparisons tolerate float rounding of `i·1000/fps`.
const DUE_EPS_MS: f64 = 1e-3;
/// Recent samples kept per latency metric.
const SAMPLE_CAP: usize = 8192;

/// A bounded set of recent samples with its all-time maximum.
#[derive(Debug, Clone, Default)]
pub struct Samples {
    recent: VecDeque<f32>,
    max: Option<f32>,
    count: u64,
}

impl Samples {
    pub fn push(&mut self, x: f32) {
        if self.recent.len() == SAMPLE_CAP {
            self.recent.pop_front();
        }
        self.recent.push_back(x);
        self.max = Some(self.max.map_or(x, |m| m.max(x)));
        self.count += 1;
    }

    pub fn count(&self) -> u64 {
        self.count
    }

    /// The `q` quantile (0..=1) of the recent samples, nearest rank.
    pub fn quantile(&self, q: f32) -> Option<f32> {
        if self.recent.is_empty() {
            return None;
        }
        let mut v: Vec<f32> = self.recent.iter().copied().collect();
        v.sort_by(f32::total_cmp);
        let rank = ((q * v.len() as f32).ceil() as usize).clamp(1, v.len());
        Some(v[rank - 1])
    }

    pub fn summary(&self) -> serde_json::Value {
        let r = |x: Option<f32>| x.map(|x| (x * 10.0).round() / 10.0);
        serde_json::json!({"p50": r(self.quantile(0.5)), "p95": r(self.quantile(0.95)), "max": r(self.max),
            "n": self.count})
    }
}

/// Counters and latency distributions of one session's behavior lane.
#[derive(Debug, Clone, Default)]
pub struct LaneStats {
    /// Lane ticks since the first behavior input.
    pub ticks: u64,
    pub blocks_wall: u64,
    pub blocks_speech: u64,
    pub shown_wall: u64,
    pub shown_speech: u64,
    /// Wall frames skipped by catch-up.
    pub skipped: u64,
    /// Ticks the wall lane had no frame while it was playing (not speaking).
    pub underrun_ticks: u64,
    /// Times the wall lane ran dry.
    pub underruns: u64,
    /// Speech frames dropped because their content time had passed when they could first show.
    pub late: u64,
    /// Wall frames played while speech frames held the face.
    pub wall_hidden: u64,
    /// Frames dropped because their `speech_epoch` was older than the renderer's.
    pub stale_epoch: u64,
    /// Queued speech frames replaced by a recomputed block of the same epoch.
    pub superseded: u64,
    /// Rejected envelopes by reason.
    pub rejected: BTreeMap<&'static str, u64>,
    /// Display wall time minus frame source time (Unix ms), per displayed frame.
    pub reaction_wall_ms: Samples,
    pub reaction_speech_ms: Samples,
    /// Wall frames: display minus block arrival.
    pub lane_wait_ms: Samples,
    /// Speech frames: content time at display minus the frame's content time (≥ 0).
    pub speech_lateness_ms: Samples,
    /// Speech frames: the frame's content time minus the content time when its block arrived
    /// (negative: it arrived late).
    pub speech_lead_ms: Samples,
    /// Per block: arrival wall time minus `emitted_at_ms`.
    pub transport_ms: Samples,
    /// Per block: `emitted_at_ms` minus `source_end_ms` (post-window compute).
    pub compute_ms: Samples,
}

impl LaneStats {
    pub fn rejected_total(&self) -> u64 {
        self.rejected.values().sum()
    }
}

#[derive(Debug, Clone)]
struct WallFrame {
    w: Weights,
    epoch: u64,
    source_ms: f64,
    arrival: Instant,
}

#[derive(Debug, Clone)]
struct SpeechFrame {
    w: Weights,
    epoch: u64,
    due_ms: f64,
    period_ms: f64,
    source_ms: f64,
    lead_ms: f64,
}

/// What the lane showed last, held while nothing new arrives.
#[derive(Debug, Clone)]
struct Shown {
    w: Weights,
    epoch: u64,
}

#[derive(Debug)]
pub struct BehaviorLane {
    params: LaneParams,
    /// Render ticks per second.
    fps: u32,
    /// Ticks run so far; a block arriving now can first show on tick `ticks`.
    ticks: u64,
    wall: VecDeque<WallFrame>,
    /// The first tick the queued wall frames may show (arrival tick + preroll at a dry start).
    wall_start: u64,
    last_block_len: usize,
    /// Wall frames are playing: one has shown since the lane was cleared or a speech segment
    /// took over with no wall frame queued.
    wall_playing: bool,
    /// The playing wall lane has had a tick with no frame since its last frame.
    wall_dry: bool,
    /// Sorted by due time.
    speech: VecDeque<SpeechFrame>,
    /// The content time of the previous running tick, with its epoch.
    speech_prev: Option<(u64, f64)>,
    /// While a speech segment shows: its frame period (ms).
    speech_segment: Option<f64>,
    shown: Option<Shown>,
    release_from: Option<Instant>,
    /// (first tick, frame count) of recent wall blocks.
    arrivals: VecDeque<(u64, usize)>,
    preroll_ticks: u32,
    received: bool,
    pub stats: LaneStats,
}

impl BehaviorLane {
    pub fn new(params: LaneParams, fps: u32) -> Self {
        Self {
            params,
            fps: fps.max(1),
            ticks: 0,
            wall: VecDeque::new(),
            wall_start: 0,
            last_block_len: 0,
            wall_playing: false,
            wall_dry: false,
            speech: VecDeque::new(),
            speech_prev: None,
            speech_segment: None,
            shown: None,
            release_from: None,
            arrivals: VecDeque::new(),
            preroll_ticks: 0,
            received: false,
            stats: LaneStats::default(),
        }
    }

    /// Whether any behavior block was ever accepted: until then the lane is inert.
    pub fn received(&self) -> bool {
        self.received
    }

    pub fn preroll_ms(&self) -> f64 {
        self.preroll_ticks as f64 * 1000.0 / self.fps as f64
    }

    pub fn queued(&self) -> (usize, usize) {
        (self.wall.len(), self.speech.len())
    }

    /// Count a rejected envelope.
    pub fn reject(&mut self, code: &'static str) -> u64 {
        let n = self.stats.rejected.entry(code).or_default();
        *n += 1;
        *n
    }

    fn max_preroll_ticks(&self) -> u32 {
        (self.params.max_preroll_ms as u64 * self.fps as u64 / 1000) as u32
    }

    fn release_ticks(&self) -> u64 {
        (self.params.release_ms as u64 * self.fps as u64).div_ceil(1000).max(1)
    }

    /// Queue a validated block that arrived at `now` (`now_unix_ms` on the producer's clock).
    pub fn push(&mut self, block: &BlendshapeBlock, now: Instant, now_unix_ms: f64, clock: SpeechClock) {
        let n = block.frames.len();
        if block.speech_epoch < clock.epoch {
            // In flight across a barge-in: its epoch is already cancelled.
            self.stats.stale_epoch += n as u64;
            return;
        }
        self.received = true;
        self.stats.transport_ms.push((now_unix_ms - block.emitted_at_ms as f64) as f32);
        self.stats.compute_ms.push((block.emitted_at_ms as f64 - block.source_end_ms as f64) as f32);
        let period_ms = 1000.0 / block.fps;
        let clamp = |f: &Weights| -> Weights { std::array::from_fn(|j| f[j].clamp(0.0, 1.0)) };
        match block.clock {
            BlockClock::Wall => {
                self.stats.blocks_wall += 1;
                let arrival_tick = self.ticks;
                self.arrivals.push_back((arrival_tick, n));
                let horizon = ARRIVAL_WINDOW_S * self.fps as u64;
                while self.arrivals.len() > ARRIVAL_WINDOW
                    || self.arrivals.front().is_some_and(|(a, _)| a + horizon < arrival_tick)
                {
                    self.arrivals.pop_front();
                }
                self.preroll_ticks = self.estimate_preroll();
                if self.wall.is_empty() {
                    // A block that arrives in time continues playback seamlessly; one that
                    // starts the lane, or follows an underrun, waits out the preroll.
                    let restart = !self.wall_playing || self.wall_dry;
                    self.wall_start = arrival_tick + if restart { self.preroll_ticks as u64 } else { 0 };
                }
                for (i, f) in block.frames.iter().enumerate() {
                    self.wall.push_back(WallFrame {
                        w: clamp(f),
                        epoch: block.speech_epoch,
                        source_ms: block.frame_source_ms(i),
                        arrival: now,
                    });
                }
                self.last_block_len = n;
                if self.wall.len() > QUEUE_CAP {
                    let k = self.wall.len() - QUEUE_CAP;
                    self.wall.drain(..k);
                    self.stats.skipped += k as u64;
                }
            }
            BlockClock::Speech => {
                if self.speech.len() + n > QUEUE_CAP {
                    self.reject("speech_queue_full");
                    return;
                }
                self.stats.blocks_speech += 1;
                let start = block.content_start_ms.unwrap_or(0) as f64;
                // A recomputed look-ahead window (the caller spoke into it) replaces every
                // queued frame of its epoch due at or after its start. Shown frames are gone
                // from the queue already, so they are unaffected.
                let epoch = block.speech_epoch;
                let queued = self.speech.len();
                self.speech.retain(|f| f.epoch != epoch || f.due_ms < start - DUE_EPS_MS);
                self.stats.superseded += (queued - self.speech.len()) as u64;
                for (i, f) in block.frames.iter().enumerate() {
                    let due_ms = start + i as f64 * period_ms;
                    let lead_ms = if epoch == clock.epoch { due_ms - clock.content_ms } else { due_ms };
                    self.speech.push_back(SpeechFrame {
                        w: clamp(f),
                        epoch,
                        due_ms,
                        period_ms,
                        source_ms: block.frame_source_ms(i),
                        lead_ms,
                    });
                }
                self.speech.make_contiguous().sort_by(|a, b| a.due_ms.total_cmp(&b.due_ms));
            }
        }
    }

    /// The smallest preroll (ticks) whose replay of the recent arrivals keeps underrun ticks at
    /// or below the target share of played frames. A gap longer than the release is a restart
    /// (the producer paused, e.g. while speech blocks played), not jitter: no preroll within the
    /// bound could cover it, so it is left out.
    fn estimate_preroll(&self) -> u32 {
        let frames: usize = self.arrivals.iter().map(|(_, n)| n).sum();
        if frames == 0 {
            return 0;
        }
        let restart = self.release_ticks();
        let max = self.max_preroll_ticks();
        let underruns = |p: u64| {
            let mut dry_at: Option<u64> = None;
            let mut under = 0u64;
            for &(a, n) in &self.arrivals {
                let n = n as u64;
                dry_at = Some(match dry_at {
                    Some(d) if d >= a => a + (d - a + n).min(p + n),
                    Some(d) if a - d <= restart => {
                        under += a - d + p;
                        a + p + n
                    }
                    _ => a + p + n,
                });
            }
            under
        };
        let budget = self.params.underrun_target.max(0.0) as f64 * frames as f64;
        (0..=max).find(|&p| underruns(p as u64) as f64 <= budget).unwrap_or(max)
    }

    /// Drop every queued frame older than `epoch` (barge-in), before the next displayed frame.
    pub fn barge(&mut self, epoch: u64) {
        let before = self.wall.len() + self.speech.len();
        self.wall.retain(|f| f.epoch >= epoch);
        self.speech.retain(|f| f.epoch >= epoch);
        self.stats.stale_epoch += (before - self.wall.len() - self.speech.len()) as u64;
        if self.shown.as_ref().is_some_and(|s| s.epoch < epoch) {
            self.shown = None;
            self.release_from = None;
        }
        if self.wall.is_empty() {
            self.wall_playing = false;
            self.wall_dry = false;
        }
        self.speech_prev = None;
        self.speech_segment = None;
    }

    /// One render tick: the lane's contribution (an ungated ARKit-52 frame, eased toward neutral
    /// on underrun), or `None` when it has nothing to show.
    pub fn tick(&mut self, now: Instant, now_unix_ms: f64, clock: SpeechClock) -> Option<Weights> {
        if !self.received {
            return None;
        }
        let t = self.ticks;
        self.ticks += 1;
        self.stats.ticks += 1;
        if self.wall.front().is_some_and(|f| f.epoch < clock.epoch)
            || self.speech.front().is_some_and(|f| f.epoch < clock.epoch)
        {
            self.barge(clock.epoch);
        }

        // Speech frames on the content clock.
        let mut speech_shown = None;
        if clock.running {
            let prev = self.speech_prev.filter(|(e, _)| *e == clock.epoch).map(|(_, c)| c);
            let mut newest: Option<SpeechFrame> = None;
            while self.speech.front().is_some_and(|f| f.due_ms <= clock.content_ms + DUE_EPS_MS) {
                let f = self.speech.pop_front().expect("checked");
                // Due at an earlier tick and still queued: it arrived after its content time.
                // Otherwise it became due since the previous tick, and a newer due one wins.
                let missed = prev.is_some_and(|p| f.due_ms <= p + DUE_EPS_MS);
                if missed || newest.replace(f).is_some() {
                    self.stats.late += 1;
                }
            }
            self.speech_prev = Some((clock.epoch, clock.content_ms));
            if let Some(f) = newest {
                self.stats.shown_speech += 1;
                self.stats.reaction_speech_ms.push((now_unix_ms - f.source_ms) as f32);
                self.stats.speech_lateness_ms.push((clock.content_ms - f.due_ms) as f32);
                self.stats.speech_lead_ms.push(f.lead_ms as f32);
                tracing::debug!(target: "timing", stage = "behavior_frame", clock = "speech",
                    reaction_ms = now_unix_ms - f.source_ms, lateness_ms = clock.content_ms - f.due_ms,
                    lead_ms = f.lead_ms, epoch = f.epoch);
                self.speech_segment = Some(f.period_ms);
                speech_shown = Some(Shown { w: f.w, epoch: f.epoch });
                if self.wall.is_empty() {
                    // Listening blocks pause while she speaks: not an underrun.
                    self.wall_playing = false;
                    self.wall_dry = false;
                }
            } else if let Some(period) = self.speech_segment {
                // Between two frames of a segment: hold the speech face, unless the segment ended.
                let next = self.speech.front().map(|f| f.due_ms - clock.content_ms);
                if !next.is_some_and(|gap| gap <= 2.0 * period) {
                    self.speech_segment = None;
                }
            }
        } else {
            self.speech_segment = None;
        }
        let speaking = self.speech_segment.is_some();

        // Wall frames, one per tick, behind the preroll, with catch-up.
        let bound = self.preroll_ticks as usize + self.last_block_len.max(self.params.catch_up_frames as usize);
        if self.wall.len() > bound {
            let k = self.wall.len() - bound;
            self.wall.drain(..k);
            self.stats.skipped += k as u64;
        }
        let wall = if t >= self.wall_start { self.wall.pop_front() } else { None };
        let mut wall_shown = None;
        match wall {
            Some(_) if speaking => self.stats.wall_hidden += 1,
            Some(f) => {
                self.stats.shown_wall += 1;
                let wait = now.saturating_duration_since(f.arrival).as_secs_f64() * 1000.0;
                self.stats.reaction_wall_ms.push((now_unix_ms - f.source_ms) as f32);
                self.stats.lane_wait_ms.push(wait as f32);
                tracing::debug!(target: "timing", stage = "behavior_frame", clock = "wall",
                    reaction_ms = now_unix_ms - f.source_ms, lane_wait_ms = wait, epoch = f.epoch,
                    preroll_ms = self.preroll_ms());
                self.wall_playing = true;
                self.wall_dry = false;
                wall_shown = Some(Shown { w: f.w, epoch: f.epoch });
            }
            None if !speaking && self.wall_playing => {
                if !self.wall_dry {
                    self.wall_dry = true;
                    self.stats.underruns += 1;
                }
                self.stats.underrun_ticks += 1;
            }
            None => {}
        }

        if let Some(shown) = speech_shown.or(wall_shown) {
            self.release_from = None;
            let w = shown.w;
            self.shown = Some(shown);
            return Some(w);
        }
        if speaking {
            // Holding the current speech frame between due times.
            return self.shown.as_ref().map(|s| s.w);
        }
        let shown = self.shown.as_ref()?;
        let since = *self.release_from.get_or_insert(now);
        let release = Duration::from_millis(self.params.release_ms as u64).as_secs_f32();
        let k = if release <= 0.0 { 0.0 } else { 1.0 - now.saturating_duration_since(since).as_secs_f32() / release };
        if k <= 0.0 {
            self.shown = None;
            self.release_from = None;
            return None;
        }
        Some(std::array::from_fn(|i| shown.w[i] * k))
    }

    /// The session telemetry snapshot (`kind: "behavior_lane_stats"`).
    pub fn snapshot(&self) -> serde_json::Value {
        let s = &self.stats;
        serde_json::json!({
            "kind": "behavior_lane_stats",
            "source": "cc_render",
            "ticks": s.ticks,
            "preroll_ms": (self.preroll_ms() * 10.0).round() / 10.0,
            "queued": {"wall": self.wall.len(), "speech": self.speech.len()},
            "blocks": {"wall": s.blocks_wall, "speech": s.blocks_speech},
            "shown": {"wall": s.shown_wall, "speech": s.shown_speech},
            "reaction_latency_ms": {"wall": s.reaction_wall_ms.summary(), "speech": s.reaction_speech_ms.summary()},
            "lane_wait_ms": s.lane_wait_ms.summary(),
            "speech_lateness_ms": s.speech_lateness_ms.summary(),
            "speech_lead_ms": s.speech_lead_ms.summary(),
            "transport_ms": s.transport_ms.summary(),
            "compute_ms": s.compute_ms.summary(),
            "counters": {
                "skipped": s.skipped,
                "underruns": s.underruns,
                "underrun_ticks": s.underrun_ticks,
                "late": s.late,
                "wall_hidden": s.wall_hidden,
                "stale_epoch": s.stale_epoch,
                "superseded": s.superseded,
                "rejected": s.rejected_total(),
            },
            "rejected": s.rejected,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FPS: u32 = 30;
    const TICK: Duration = Duration::from_nanos(33_333_333);

    fn frame(v: f32) -> Weights {
        [v; ARKIT_52]
    }

    fn wall_block(epoch: u64, n: usize, base: f32) -> BlendshapeBlock {
        BlendshapeBlock {
            clock: BlockClock::Wall,
            fps: 30.0,
            frames: (0..n).map(|i| frame(base + i as f32 * 1e-3)).collect(),
            speech_epoch: epoch,
            content_start_ms: None,
            source_start_ms: 1_000_000,
            source_end_ms: 1_000_800,
            emitted_at_ms: 1_000_900,
        }
    }

    fn speech_block(epoch: u64, n: usize, content_start_ms: u64, base: f32) -> BlendshapeBlock {
        BlendshapeBlock {
            clock: BlockClock::Speech,
            content_start_ms: Some(content_start_ms),
            ..wall_block(epoch, n, base)
        }
    }

    /// A lane driven by a simulated 30 fps render clock.
    struct Rig {
        lane: BehaviorLane,
        t0: Instant,
        tick: u32,
        clock: SpeechClock,
        spoken: u32,
    }

    impl Rig {
        fn new() -> Self {
            Self {
                lane: BehaviorLane::new(LaneParams::default(), FPS),
                t0: Instant::now(),
                tick: 0,
                clock: SpeechClock { epoch: 0, content_ms: 0.0, running: false },
                spoken: 0,
            }
        }
        fn now(&self) -> Instant {
            self.t0 + TICK * self.tick
        }
        fn unix(&self) -> f64 {
            1_001_000.0 + self.tick as f64 * 1000.0 / 30.0
        }
        fn push(&mut self, b: &BlendshapeBlock) {
            let (now, unix) = (self.now(), self.unix());
            self.lane.push(b, now, unix, self.clock);
        }
        fn step(&mut self) -> Option<Weights> {
            let (now, unix) = (self.now(), self.unix());
            let out = self.lane.tick(now, unix, self.clock);
            self.tick += 1;
            out
        }
        /// Run one tick with speech playing: content advances one tick after it.
        fn speak(&mut self) -> Option<Weights> {
            self.clock.running = true;
            self.clock.content_ms = self.spoken as f64 * 1000.0 / 30.0;
            self.spoken += 1;
            self.step()
        }
    }

    #[test]
    fn inert_without_input() {
        let mut rig = Rig::new();
        for _ in 0..100 {
            assert_eq!(rig.step(), None);
        }
        assert!(!rig.lane.received());
        assert_eq!(rig.lane.stats.ticks, 0);
    }

    #[test]
    fn steady_arrivals_need_no_preroll_and_show_on_the_next_tick() {
        let mut rig = Rig::new();
        // A jittery start raises the preroll ...
        for (k, gap) in [24u32, 27, 22, 27, 21, 27].into_iter().enumerate() {
            rig.push(&wall_block(0, 24, k as f32 * 0.01));
            for _ in 0..gap {
                rig.step();
            }
        }
        assert!(rig.lane.preroll_ticks > 0, "jitter needs a preroll");
        assert!(rig.lane.preroll_ticks <= 3, "capped at 100 ms");
        // ... and steady 0.8 s blocks bring it back to zero once the jitter leaves the window.
        for k in 0..40 {
            let block = wall_block(0, 24, 0.5 + k as f32 * 0.01);
            rig.push(&block);
            let first = rig.step().expect("a frame");
            if k >= 30 {
                assert_eq!(rig.lane.preroll_ticks, 0, "block {k}");
                assert_eq!(first, block.frames[0], "block {k}: first frame on the tick after arrival");
            }
            for _ in 1..24 {
                rig.step();
            }
        }
        assert_eq!(rig.lane.preroll_ms(), 0.0);
    }

    #[test]
    fn late_block_underruns_eases_out_and_resumes() {
        let mut rig = Rig::new();
        rig.push(&wall_block(0, 3, 0.5));
        for _ in 0..3 {
            assert!(rig.step().is_some());
        }
        // Dry: hold and ease to neutral within the 300 ms release (9 ticks).
        let mut last = 1.0;
        let mut gone_at = None;
        for i in 0..15 {
            match rig.step() {
                Some(w) => {
                    assert!(w[0] <= last + 1e-6, "eases, never rises");
                    last = w[0];
                }
                None => {
                    gone_at.get_or_insert(i);
                }
            }
        }
        assert!(gone_at.is_some_and(|i| i <= 10), "neutral within the release, at {gone_at:?}");
        assert_eq!(rig.lane.stats.underruns, 1);
        assert_eq!(rig.lane.stats.underrun_ticks, 15);
        let next = wall_block(0, 24, 0.2);
        rig.push(&next);
        assert_eq!(rig.step(), Some(next.frames[0]), "playback resumes from the new block");
    }

    #[test]
    fn backlog_after_a_stall_is_skipped_down_to_the_bound() {
        let mut rig = Rig::new();
        rig.push(&wall_block(0, 24, 0.1));
        for _ in 0..40 {
            rig.step();
        }
        // Three blocks within one tick.
        let newest = wall_block(0, 24, 0.7);
        rig.push(&wall_block(0, 24, 0.3));
        rig.push(&wall_block(0, 24, 0.5));
        rig.push(&newest);
        let shown = rig.step().unwrap();
        let bound = rig.lane.preroll_ticks as usize + 24;
        assert_eq!(rig.lane.stats.skipped as usize, 72 - bound);
        if rig.lane.preroll_ticks == 0 {
            assert_eq!(shown, newest.frames[0], "the displayed frame is from the newest block");
        }
        assert!(rig.lane.queued().0 < bound);
    }

    #[test]
    fn a_window_sent_progressively_in_small_blocks_is_not_skipped() {
        // The ELLSA node emits each 0.8 s window as six 4-frame blocks within ~100 ms of each
        // other (one per decoded motion step), then nothing until the next window.
        let mut rig = Rig::new();
        let mut shown = Vec::new();
        for window in 0..30u32 {
            for step in 0..6u32 {
                // Values rise frame by frame across blocks (each block spans 4e-4).
                rig.push(&wall_block(0, 4, (window * 6 + step) as f32 * 4e-3));
                if step % 2 == 1 {
                    shown.extend(rig.step());
                }
            }
            for _ in 3..24 {
                shown.extend(rig.step());
            }
        }
        assert_eq!(rig.lane.stats.skipped, 0, "catch-up must keep the rest of the window");
        let late: Vec<_> = shown.iter().skip(240).collect();
        assert!(late.windows(2).all(|w| w[1][0] >= w[0][0]), "frames play in order");
        assert!(rig.lane.stats.underrun_ticks <= 24, "steady state does not underrun: {}", rig.lane.stats.underrun_ticks);
    }

    #[test]
    fn barge_in_drops_every_older_frame_before_the_next_display() {
        let mut rig = Rig::new();
        rig.push(&wall_block(4, 24, 0.4));
        rig.push(&speech_block(4, 24, 100, 0.6));
        assert!(rig.step().is_some());
        rig.lane.barge(5);
        rig.clock = SpeechClock { epoch: 5, content_ms: 0.0, running: false };
        assert_eq!(rig.lane.queued(), (0, 0));
        assert_eq!(rig.step(), None, "no held stale frame either");
        // An in-flight block of the cancelled epoch is dropped on arrival.
        rig.push(&wall_block(4, 24, 0.4));
        assert_eq!(rig.lane.queued(), (0, 0));
        assert_eq!(rig.lane.stats.stale_epoch, 24 + 23 + 24);
        // The new epoch plays normally.
        let fresh = wall_block(5, 24, 0.9);
        rig.push(&fresh);
        assert_eq!(rig.step(), Some(fresh.frames[0]));
    }

    #[test]
    fn speech_frames_show_on_their_content_tick() {
        let mut rig = Rig::new();
        rig.clock.epoch = 2;
        let b = speech_block(2, 24, 200, 0.3);
        rig.push(&b);
        // Not before its content time, and nothing while no speech plays.
        for _ in 0..5 {
            assert_eq!(rig.step(), None);
        }
        let mut shown = Vec::new();
        for _ in 0..40 {
            let out = rig.speak();
            if let Some(w) = out {
                shown.push((rig.clock.content_ms, w));
            }
        }
        // Each frame appears on the tick its content time is reached, within one tick.
        let firsts: Vec<_> = b.frames.iter().map(|f| shown.iter().find(|(_, w)| w == f).map(|(c, _)| *c)).collect();
        for (i, at) in firsts.iter().enumerate() {
            let due = 200.0 + i as f64 * 1000.0 / 30.0;
            let at = at.unwrap_or_else(|| panic!("frame {i} never shown"));
            assert!(at >= due - 1e-6 && at - due < 1000.0 / 30.0, "frame {i}: due {due}, shown at {at}");
        }
        assert_eq!(rig.lane.stats.late, 0);
        let lateness = rig.lane.stats.speech_lateness_ms.quantile(1.0).unwrap();
        assert!(lateness < 1000.0 / 30.0);
    }

    #[test]
    fn late_speech_frames_are_dropped_not_shown_late() {
        let mut rig = Rig::new();
        // Speech plays; the previous tick saw content 180 ms.
        rig.clock = SpeechClock { epoch: 0, content_ms: 180.0, running: true };
        assert_eq!(rig.step(), None);
        // A block starting at content 0 arrives: frames 0..=5 (0..167 ms) have passed.
        let b = speech_block(0, 24, 0, 0.3);
        rig.push(&b);
        rig.clock.content_ms = 213.3;
        assert_eq!(rig.step(), Some(b.frames[6]), "display continues from the first frame not yet due");
        assert_eq!(rig.lane.stats.late, 6);
        rig.clock.content_ms = 246.7;
        assert_eq!(rig.step(), Some(b.frames[7]));
        assert_eq!(rig.lane.stats.late, 6);
        // Lead is recorded for displayed frames: frame 6 (200 ms) arrived at content 180 ms.
        assert_eq!(rig.lane.stats.speech_lead_ms.quantile(0.0), Some(20.0));
        assert_eq!(rig.lane.stats.speech_lead_ms.count(), 2);
    }

    #[test]
    fn speech_frames_take_precedence_over_wall_frames() {
        let mut rig = Rig::new();
        let wall = wall_block(0, 60, 0.1);
        rig.push(&wall);
        assert_eq!(rig.step(), Some(wall.frames[0]));
        let speech = speech_block(0, 10, 0, 0.8);
        rig.push(&speech);
        for i in 0..10 {
            assert_eq!(rig.speak(), Some(speech.frames[i]), "speech frame {i}");
        }
        assert_eq!(rig.lane.stats.wall_hidden, 10);
        // The segment ends: back to wall frames, which kept advancing.
        rig.clock.running = false;
        assert_eq!(rig.step(), Some(wall.frames[11]));
    }

    #[test]
    fn recomputed_speech_block_replaces_queued_frames() {
        let mut rig = Rig::new();
        let first = speech_block(0, 24, 1000, 0.2);
        let replacement = speech_block(0, 24, 1000, 0.7);
        rig.push(&first);
        // Speech plays but nothing is due yet (content < 1000 ms).
        for _ in 0..5 {
            assert_eq!(rig.speak(), None);
        }
        rig.push(&replacement);
        assert_eq!(rig.lane.stats.superseded, 24);
        assert_eq!(rig.lane.queued().1, 24);
        let mut shown = 0;
        for _ in 0..60 {
            if let Some(w) = rig.speak() {
                assert!(!first.frames.contains(&w), "a superseded frame was displayed");
                shown += replacement.frames.contains(&w) as usize;
            }
        }
        assert_eq!(shown, 24 + 1, "every replacement frame, the last held one release tick");
        assert_eq!(rig.lane.stats.late, 0);
        // A later recompute from mid-window keeps what already showed and the frames before it.
        let mut rig = Rig::new();
        rig.push(&speech_block(1, 24, 0, 0.2));
        rig.clock.epoch = 1;
        for _ in 0..4 {
            rig.speak();
        }
        rig.push(&speech_block(1, 12, 400, 0.7));
        assert_eq!(rig.lane.stats.superseded, 12, "frames due at 400 ms and later");
        assert_eq!(rig.lane.queued().1, 8 + 12);
    }

    #[test]
    fn telemetry_reports_latency_and_counters() {
        let mut rig = Rig::new();
        rig.push(&wall_block(0, 24, 0.1));
        for _ in 0..24 {
            rig.step();
        }
        let snap = rig.lane.snapshot();
        assert_eq!(snap["kind"], "behavior_lane_stats");
        assert_eq!(snap["shown"]["wall"], 24);
        assert_eq!(snap["reaction_latency_ms"]["wall"]["n"], 24);
        // Frame 0's source is 1_000_000, displayed at 1_001_000: 1 s.
        assert_eq!(rig.lane.stats.reaction_wall_ms.quantile(0.0).unwrap(), 1000.0);
        assert_eq!(snap["transport_ms"]["p50"], 100.0);
        assert_eq!(snap["compute_ms"]["p50"], 100.0);
        assert_eq!(snap["counters"]["underruns"], 0);
        assert_eq!(snap["lane_wait_ms"]["n"], 24);
    }
}
