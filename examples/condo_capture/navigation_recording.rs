//! Live normal navigation through CcRenderNode and the registered scene daemon.
//! The capture observes raw frames; all motion requests and handoffs belong to the node.
use cc_render_plugin::cc_render::{
    CcRenderConfig, CcRenderNode, CcRenderer,
    renderer::{ArkitPose, RenderedFrame, Renderer, SceneState, SkeletalPose},
    office::controller::OfficeCommand,
};
use remotemedia_plugin_sdk::{traits::streaming::{AsyncStreamingNode, Tick}, types::RuntimeData};
use serde_json::{json, Value};
use std::{fs::File, io::{BufRead, BufReader, Write}, os::unix::net::UnixStream,
    path::Path, sync::{Arc, mpsc}, time::{Duration, Instant}};

struct CaptureRenderer {
    inner: Arc<CcRenderer>,
    frames: parking_lot::Mutex<Vec<RenderedFrame>>,
}
impl Renderer for CaptureRenderer {
    fn push_pose(&self, pose: ArkitPose) { self.inner.push_pose(pose); }
    fn push_skeletal_pose(&self, pose: Option<SkeletalPose>) { self.inner.push_skeletal_pose(pose); }
    fn drain_frames(&self, _: &mut Vec<RenderedFrame>) {
        self.inner.drain_frames(&mut self.frames.lock());
    }
    fn is_ready(&self) -> bool { self.inner.is_ready() }
    fn skeletal_queue_depth(&self) -> usize { self.inner.skeletal_queue_depth() }
    fn office_command(&self, command: OfficeCommand) { self.inner.office_command(command); }
    fn scene_state(&self) -> SceneState { self.inner.scene_state() }
    fn grab(&self, cmd: cc_render_plugin::cc_render::GrabCmd) { self.inner.grab(cmd); }
    fn release(&self, hand: cc_render_plugin::cc_render::Hand) { self.inner.release(hand); }
    fn grab_config(&self) -> Option<cc_render_plugin::cc_render::GrabConfig> { self.inner.grab_config() }
}

pub struct NavigationCapture {
    node: CcRenderNode,
    renderer: Arc<CaptureRenderer>,
    runtime: tokio::runtime::Runtime,
    requests: mpsc::SyncSender<Value>,
    responses: mpsc::Receiver<Result<(Value, Value), String>>,
    events: File,
    goals: File,
    target: String,
    session: String,
    submitted: bool,
    ticks: u64,
    started: Instant,
    prompt: Option<super::prompt_recording::TimedPrompt>,
    prompt_report: std::path::PathBuf,
    caddy: Option<super::caddy_recording::CaddyTask>,
    caddy_report: std::path::PathBuf,
    /// CC_CONDO_AFTER_NAV_SIT=1: after navigation to the target completes, sit on it (v3 `sit`).
    sit_after: bool,
    sit_submitted: bool,
    /// CC_CONDO_CUT: a `camera_view` message (JSON) sent once the sit completes.
    cut_after_sit: Option<Value>,
}

fn ingest(runtime: &tokio::runtime::Runtime, node: &CcRenderNode, value: Value) -> anyhow::Result<()> {
    runtime.block_on(node.process_streaming(RuntimeData::Json(value), None, |_| Ok(())))?;
    Ok(())
}

fn worker(socket: UnixStream, receiver: mpsc::Receiver<Value>, sender: mpsc::Sender<Result<(Value, Value), String>>,
          mut requests: File, mut responses: File) {
    let mut reader = BufReader::new(socket);
    for request in receiver {
        let result = (|| -> anyhow::Result<Value> {
            writeln!(requests, "{request}")?; requests.flush()?;
            writeln!(reader.get_mut(), "{request}")?;
            let mut line = String::new();
            anyhow::ensure!(reader.read_line(&mut line)? > 0, "navigation daemon disconnected");
            let response: Value = serde_json::from_str(&line)?;
            writeln!(responses, "{response}")?; responses.flush()?;
            Ok(response)
        })().map(|response| (request, response)).map_err(|error| error.to_string());
        let failed = result.is_err();
        if sender.send(result).is_err() || failed { break; }
    }
}

impl NavigationCapture {
    pub fn task_finished(&self) -> bool { self.caddy.as_ref().is_some_and(|task| task.finished()) }

    pub fn from_env(renderer: Arc<CcRenderer>, out: &Path, avatar: &str) -> anyhow::Result<Option<Self>> {
        let Ok(target) = std::env::var("CC_CONDO_NAVIGATE") else { return Ok(None) };
        let prompt = super::prompt_recording::TimedPrompt::from_env()?;
        let caddy = super::caddy_recording::CaddyTask::from_env(&serde_json::to_value(renderer.scene_state())?)?;
        anyhow::ensure!(prompt.is_none() || caddy.is_none(), "choose timed prompt or caddy task");
        let sit_after = std::env::var("CC_CONDO_AFTER_NAV_SIT").as_deref() == Ok("1");
        anyhow::ensure!(!sit_after || (prompt.is_none() && caddy.is_none()),
            "sitting after navigation excludes the timed prompt and caddy task");
        let cut_after_sit = match std::env::var("CC_CONDO_CUT") {
            Ok(text) => {
                let mut cut: Value = serde_json::from_str(&text)?;
                cut["kind"] = json!("camera_view");
                anyhow::ensure!(sit_after, "CC_CONDO_CUT applies after sitting (CC_CONDO_AFTER_NAV_SIT=1)");
                Some(cut)
            }
            Err(_) => None,
        };
        anyhow::ensure!(std::env::var_os("CC_CONDO_NATIVE_PACKETS").is_none(), "navigation and packet replay are exclusive");
        let mut socket = BufReader::new(UnixStream::connect(std::env::var("ARDY_SOCKET")?)?);
        socket.get_ref().set_read_timeout(Some(Duration::from_secs(120)))?;
        let mut line = String::new(); socket.read_line(&mut line)?;
        let ready: Value = serde_json::from_str(&line)?;
        std::fs::write(out.join("navigation-ready.json"), serde_json::to_vec_pretty(&ready)?)?;
        let renderer = Arc::new(CaptureRenderer { inner: renderer, frames: Default::default() });
        let node = CcRenderNode::with_renderer(CcRenderConfig {
            glb_path: avatar.into(), scene_key_file: Some(std::env::var("CC_CONDO_SCENE_KEY")?.into()),
            // Native seat geometry (the calibration's renderer-geometry.json) enables `sit`, as
            // the managed ARDY launcher provides it to the live CcRenderNode.
            scene_geometry_file: std::env::var_os("CC_CONDO_SCENE_GEOMETRY").map(Into::into),
            ..Default::default()
        }, renderer.clone());
        let runtime = tokio::runtime::Builder::new_current_thread().enable_all().build()?;
        ingest(&runtime, &node, json!({"kind":"motion_capabilities", "scene_sampler":ready["scene_sampler"]}))?;
        let (requests, request_rx) = mpsc::sync_channel(1);
        let (response_tx, responses) = mpsc::channel();
        let request_file = File::create(out.join("navigation-requests.ndjson"))?;
        let response_file = File::create(out.join("navigation-responses.ndjson"))?;
        std::thread::spawn(move || worker(socket.into_inner(), request_rx, response_tx, request_file, response_file));
        let mut this = Self { node, renderer, runtime, requests, responses,
            events: File::create(out.join("navigation-events.ndjson"))?,
            goals: File::create(out.join("navigation-goals.ndjson"))?, target,
            session: format!("{}-731", out.file_name().unwrap().to_string_lossy()), submitted:false,
            ticks:0, started:Instant::now(), prompt, prompt_report:out.join("prompt-duration.json"),
            caddy, caddy_report:out.join("caddy-task.json"), sit_after, sit_submitted:false, cut_after_sit };
        this.goal(1, 0, 2, json!({"description":"A person stands relaxed in the room."}))?;
        Ok(Some(this))
    }

    fn goal(&mut self, revision: u64, pts: u64, version: u8, goal: Value) -> anyhow::Result<()> {
        let request = json!({"kind":"motion_goal", "version":version, "session_id":self.session,
            "generation_revision":revision, "pts_ms":pts, "seed":731, "goal":goal});
        writeln!(self.goals, "{request}")?; self.goals.flush()?;
        ingest(&self.runtime, &self.node, request)
    }

    fn receive(&mut self) -> anyhow::Result<()> {
        while let Ok(result) = self.responses.try_recv() {
            let (envelope, response) = result.map_err(anyhow::Error::msg)?;
            if let Some(error) = response.get("error") {
                ingest(&self.runtime, &self.node, json!({"kind":"motion_error","error":error}))?;
                self.observe_event(json!({"kind":"worker_error","error":error}))?;
                continue;
            }
            for frame in response["frames"].as_array().ok_or_else(|| anyhow::anyhow!("missing native frames"))? {
                ingest(&self.runtime, &self.node, frame.clone())?;
            }
            let request = if envelope["kind"] == "scene_step" {
                let payload: Value = serde_json::from_str(envelope["payload"].as_str().unwrap())?;
                payload["request"].clone()
            } else { envelope };
            ingest(&self.runtime, &self.node, json!({"kind":"motion_tick", "session_id":request["session_id"],
                "generation_revision":request["generation_revision"], "pts_ms":request["pts_ms"]}))?;
        }
        Ok(())
    }

    pub fn advance(&mut self, frames: &mut Vec<RenderedFrame>) -> anyhow::Result<()> {
        if self.started.elapsed().as_secs_f64() * 30. < self.ticks as f64 { return Ok(()); }
        self.receive()?;
        if !self.submitted {
            if let Some(office) = self.renderer.scene_state().office.filter(|o| o.avatar.ready
                && o.avatar.native_stream.as_ref().is_some_and(|s| s.session_id == self.session)) {
                self.goal(2, office.avatar.displayed_pts_ms, 3,
                    json!({"operation":"navigate", "target_id":self.target, "pace":"normal"}))?;
                self.submitted = true;
            }
        }
        let outputs = Arc::new(parking_lot::Mutex::new(Vec::new()));
        let sink = outputs.clone();
        self.runtime.block_on(self.node.tick(Tick {clock_id:"condo-navigation".into(),
            pts_us:self.started.elapsed().as_micros() as u64, frame_idx:self.ticks, deadline_us:0}, None,
            Box::new(move |value| { if let RuntimeData::Json(value) = value { sink.lock().push(value); } Ok(()) })))?;
        self.ticks += 1;
        for value in outputs.lock().drain(..) {
            if matches!(value["kind"].as_str(), Some("motion_goal" | "scene_step")) {
                self.requests.try_send(value)?;
            } else {
                self.observe_event(value)?;
            }
        }
        if let Some(prompt) = self.prompt.as_mut() { prompt.save(&self.prompt_report)?; }
        if let Some(caddy) = self.caddy.as_ref() { caddy.save(&self.caddy_report)?; }
        self.events.flush()?;
        frames.append(&mut self.renderer.frames.lock());
        Ok(())
    }

    fn observe_event(&mut self, value:Value) -> anyhow::Result<()> {
        writeln!(self.events, "{value}")?;
        if value["kind"] == "motion_goal_status" && value["status"] == "completed"
            && value["goal"]["goal"]["operation"] == "sit" && value["goal"]["session_id"] == self.session.as_str() {
            if let Some(cut) = self.cut_after_sit.take() {
                writeln!(self.events, "{}", json!({"kind":"camera_cut_sent", "cut":cut}))?;
                ingest(&self.runtime, &self.node, cut)?;
            }
        }
        if self.sit_after && !self.sit_submitted {
            let goal = &value["goal"];
            if value["kind"] == "motion_goal_status" && value["status"] == "completed"
                && goal["session_id"] == self.session.as_str() && goal["generation_revision"] == 2
                && goal["goal"]["operation"] == "navigate" && goal["goal"]["target_id"] == self.target.as_str() {
                if let Some(pts) = value["displayed_pts_ms"].as_u64() {
                    self.sit_submitted = true;
                    let target = self.target.clone();
                    self.goal(3, pts, 3, json!({"operation":"sit", "target_id":target}))?;
                }
            }
        }
        let next = self.prompt.as_mut().and_then(|p| p.observe(&value, &self.session, &self.target));
        if let Some((revision, pts, description)) = next {
            self.goal(revision, pts, 2, json!({"description":description}))?;
        }
        let action = self.caddy.as_mut().and_then(|task| task.observe(&value,&self.session,
            &self.target,&self.renderer.inner.water_state()));
        match action {
            Some(super::caddy_recording::Action::Goal(revision,pts,version,goal)) => self.goal(revision,pts,version,goal)?,
            None => {},
        }
        Ok(())
    }
}
