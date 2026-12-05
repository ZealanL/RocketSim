//! Opt-in RocketGPU external worker for the RLPR exact metric.
//!
//! The worker runs one C++ subprocess for one recording job. The Rust side
//! sends a seed, target controls, and optional pad credits for each window. The C++
//! side builds a fresh Soccar arena for each window, steps it, and returns one
//! body state per available car and one ball state.
//!
//! The seed control record is the input that produced the seed row. The worker
//! imports it as the previous controls and keeps its jump bit. The first target
//! row's `prev_controls` is the next input; the worker installs it with
//! `SetControls` before the first step. The copy of the next input that the
//! state import sees has its jump bit clear. RocketGPU would otherwise read a
//! captured active jump or flip at timer zero as a new start and clear the
//! captured flags.
//!
//! The worker applies the seed car and ball state, the recorded world contact
//! normal and wheel contact set, the captured car and ball inverse inertia,
//! the recorded boost pad cooldowns, and the validated v12 ball sleep state.
//! The wheel set is authoritative, including a set with no contact: the wire
//! always carries all four recorded bits. It maps the seed bump victim slot to
//! the arena car that holds that recording slot.
//!
//! The worker does not restore collision manifolds, warmstart impulses, ball
//! interpolation state, or pad pickup history. Do not treat the worker as a
//! full native state replay.
//!
//! The protocol is binary and little-endian. It sends floats as their 32-bit
//! bit patterns, never as decimal text. The car count is bounded to 8 and a
//! window is bounded to [`MAX_WINDOW_TARGETS`] target rows.
//!
//! The visited slice holds the available cars in recording-slot order, then
//! the ball. Use the seed row availability mask to map the slice back to
//! recording slots.
//!
//! The C++ worker is `rg_rlpr_worker` in `tools/rocketgpu-parity`. Build it
//! with the pinned RocketGPU portable scalar CPU CMake profile.

use std::{
    io::{self, BufReader, BufWriter, Read, Write},
    path::Path,
    process::{Child, ChildStderr, ChildStdin, ChildStdout, Command, Stdio},
    sync::{Arc, Mutex},
    thread::{self, JoinHandle},
};

use glam::{Mat3A, Vec3A};
use rocketsim::{ActivationState, CarControls, CarState, PhysState, Team};
use rocketsim_test::rlpr::{
    cpp_records::{CarRecord, ControlsRecord},
    tick_record::TickRecord,
};

use crate::v3::{PadCredit, ReplaySeed};

const PROTOCOL_VERSION: u16 = 2;
const READY_MAGIC: u32 = 0x5752_4752;
const WINDOW_REQUEST_MAGIC: u32 = 0x5152_4752;
const WINDOW_RESPONSE_MAGIC: u32 = 0x5352_4752;
const FRAME_MAGIC: u32 = 0x4647_5252;
const ERROR_FRAME_MAGIC: u32 = 0x4547_5252;
const SHUTDOWN_REQUEST_MAGIC: u32 = 0x4447_5252;
const SHUTDOWN_RESPONSE_MAGIC: u32 = 0x4147_5252;

const MAX_CARS: usize = 8;
const MAX_PADS: usize = 64;
const MAX_WINDOW_TARGETS: usize = 120_000;
const MAX_MESSAGE_BYTES: usize = 1 << 20;
const DIAGNOSTIC_CAP: usize = 64 * 1024;
const FLOATS_PER_BODY: usize = 18;

const CAR_HAS_JUMPED: u32 = 1 << 0;
const CAR_HAS_DOUBLE_JUMPED: u32 = 1 << 1;
const CAR_HAS_FLIPPED: u32 = 1 << 2;
const CAR_IS_FLIPPING: u32 = 1 << 3;
const CAR_IS_JUMPING: u32 = 1 << 4;
const CAR_JUMP_HOLD_BROKEN: u32 = 1 << 5;
const CAR_IS_SUPERSONIC: u32 = 1 << 6;
const CAR_IS_BOOSTING: u32 = 1 << 7;
const CAR_IS_AUTO_FLIPPING: u32 = 1 << 8;
const CAR_IS_DEMOED: u32 = 1 << 9;
const CAR_IS_ON_GROUND: u32 = 1 << 10;
const CAR_HAS_WORLD_CONTACT: u32 = 1 << 11;
const CAR_SUPPRESS_EXTRA_HIT: u32 = 1 << 12;
const CAR_HAS_INV_INERTIA: u32 = 1 << 13;

const BALL_HAS_SLEEP: u32 = 1 << 0;
const BALL_HAS_INV_INERTIA: u32 = 1 << 1;

const BUTTON_JUMP: u8 = 1 << 0;
const BUTTON_BOOST: u8 = 1 << 1;
const BUTTON_HANDBRAKE: u8 = 1 << 2;

/// One RocketGPU worker process.
///
/// `start` waits for the worker readiness handshake. A failure message
/// includes the captured worker stderr.
///
/// `replay_window` calls `visit` once for the seed state, then once for each
/// stepped target row. The slice holds the available cars in recording order,
/// then the ball. A callback error stops the child at once.
///
/// Call [`Worker::finish`] for a checked shutdown. Dropping the worker kills
/// the child if it is still running.
pub struct Worker {
    child: Child,
    stdin: Option<BufWriter<ChildStdin>>,
    stdout: BufReader<ChildStdout>,
    diagnostics: Arc<Mutex<Vec<u8>>>,
    stderr_thread: Option<JoinHandle<()>>,
    car_count: usize,
    next_window_id: u32,
    finished: bool,
}

impl Worker {
    /// Start a worker for one recording job.
    ///
    /// `mesh_dir` is the RocketSim collision mesh root. It holds `soccar/`.
    /// Body entries are preset indices in this order: Octane, Dominus, Plank,
    /// Breakout, Hybrid, Merc, Psyclops. Teams use recording order. The
    /// `dodge_deadzone` applies to every car.
    ///
    /// The function does not create a replay arena. The worker process loads
    /// the Soccar meshes at startup.
    ///
    /// A window visits the available cars in recording-slot order, then the
    /// ball. This matches the v3 exact backend.
    pub fn start(
        executable: &Path,
        mesh_dir: &Path,
        bodies: &[usize],
        teams: &[Team],
        dodge_deadzone: f32,
    ) -> Result<Self, String> {
        if bodies.len() > MAX_CARS {
            return Err(format!(
                "RocketGPU worker supports at most {MAX_CARS} cars, got {}",
                bodies.len()
            ));
        }
        if bodies.len() != teams.len() {
            return Err(format!(
                "RocketGPU worker got {} body entries and {} team entries",
                bodies.len(),
                teams.len()
            ));
        }
        for (slot, body) in bodies.iter().copied().enumerate() {
            if body > 6 {
                return Err(format!(
                    "RocketGPU worker car {slot} has body preset index {body}; expected 0..=6"
                ));
            }
        }
        if !dodge_deadzone.is_finite() {
            return Err("RocketGPU worker dodge deadzone is not finite".to_string());
        }
        if mesh_dir.as_os_str().is_empty() {
            return Err("RocketGPU worker mesh directory is empty".to_string());
        }

        let bodies_arg = bodies
            .iter()
            .map(usize::to_string)
            .collect::<Vec<_>>()
            .join(",");
        let teams_arg = teams
            .iter()
            .map(|team| if team.is_blue() { "0" } else { "1" })
            .collect::<Vec<_>>()
            .join(",");

        let mut command = Command::new(executable);
        command
            .arg("--mesh-dir")
            .arg(mesh_dir)
            .arg("--dodge-deadzone")
            .arg(format!("{:08x}", dodge_deadzone.to_bits()))
            .arg("--bodies")
            .arg(bodies_arg)
            .arg("--teams")
            .arg(teams_arg)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());

        let mut child = command.spawn().map_err(|error| {
            format!(
                "cannot start RocketGPU worker {}: {error}",
                executable.display()
            )
        })?;
        let Some(stdin) = child.stdin.take() else {
            let _ = child.kill();
            let _ = child.wait();
            return Err("RocketGPU worker stdin was not piped".to_string());
        };
        let Some(stdout) = child.stdout.take() else {
            let _ = child.kill();
            let _ = child.wait();
            return Err("RocketGPU worker stdout was not piped".to_string());
        };
        let Some(stderr) = child.stderr.take() else {
            let _ = child.kill();
            let _ = child.wait();
            return Err("RocketGPU worker stderr was not piped".to_string());
        };

        let diagnostics = Arc::new(Mutex::new(Vec::new()));
        let stderr_thread = spawn_stderr_reader(stderr, Arc::clone(&diagnostics));
        let mut worker = Self {
            child,
            stdin: Some(BufWriter::new(stdin)),
            stdout: BufReader::new(stdout),
            diagnostics,
            stderr_thread: Some(stderr_thread),
            car_count: bodies.len(),
            next_window_id: 1,
            finished: false,
        };
        worker.read_ready()?;
        Ok(worker)
    }

    /// Replay one window against a fresh arena.
    ///
    /// `seed` holds the state before the first target row. `targets` holds the
    /// scored rows in order. The worker receives `prev_controls` and optional
    /// pad credits, never the target motion. The seed control record is the
    /// input that produced the seed row and becomes the previous controls. The
    /// first target `prev_controls` is the next input. The visited slice holds
    /// the available cars in recording-slot order, then the ball. Every target
    /// row must keep the seed availability mask.
    ///
    /// `visit` receives the seed state, then the state after each step. A
    /// callback error kills the child before this function returns.
    pub fn replay_window(
        &mut self,
        seed: &ReplaySeed<'_>,
        targets: &[&TickRecord],
        credits: Option<&[Vec<PadCredit>]>,
        mut visit: impl FnMut(&[PhysState]) -> Result<(), String>,
    ) -> Result<(), String> {
        if self.finished {
            return Err("RocketGPU worker is not running".to_string());
        }
        let car_count = self.car_count;
        if seed.cars.len() != car_count {
            return Err(format!(
                "RocketGPU seed has {} cars, expected {car_count}",
                seed.cars.len()
            ));
        }
        if seed.row.car_records.len() < car_count {
            return Err(format!(
                "RocketGPU seed row has {} car records, expected at least {car_count}",
                seed.row.car_records.len()
            ));
        }
        let pads = if credits.is_some() {
            &[][..]
        } else {
            &seed.pads
        };
        if pads.len() > MAX_PADS {
            return Err(format!(
                "RocketGPU seed has {} boost pads, expected at most {MAX_PADS}",
                pads.len()
            ));
        }
        if credits.is_some_and(|credits| credits.len() != targets.len()) {
            return Err("pad credit step count does not match the window".to_string());
        }
        if targets.len() > MAX_WINDOW_TARGETS {
            return Err(format!(
                "RocketGPU window has {} target rows, expected at most {MAX_WINDOW_TARGETS}",
                targets.len()
            ));
        }

        let window_id = self.next_window_id;
        self.next_window_id = self.next_window_id.wrapping_add(1);

        let mut car_mask = 0u16;
        for (slot, record) in seed.row.car_records.iter().take(car_count).enumerate() {
            if record.is_available() {
                car_mask |= 1u16 << slot;
            }
        }

        let mut request = Vec::new();
        push_u32(&mut request, WINDOW_REQUEST_MAGIC);
        push_u16(&mut request, PROTOCOL_VERSION);
        push_u32(&mut request, window_id);
        push_u16(&mut request, car_count as u16);
        push_u16(&mut request, car_mask);
        push_u32(&mut request, targets.len() as u32);
        push_u16(&mut request, pads.len() as u16);
        request.push(u8::from(credits.is_some()));

        for slot in 0..car_count {
            if (car_mask & (1u16 << slot)) == 0 {
                continue;
            }
            let inv_inertia = seed
                .row
                .replay_state
                .as_ref()
                .and_then(|row| row.cars.get(slot))
                .and_then(|car| car.inv_inertia_world);
            write_seed_car(
                &mut request,
                slot,
                car_count,
                &seed.cars[slot],
                &seed.row.car_records[slot],
                inv_inertia,
            )?;
        }
        write_seed_ball(&mut request, seed)?;
        write_pads(&mut request, pads)?;
        write_targets(&mut request, targets, car_count, car_mask)?;
        if let Some(credits) = credits {
            for (step, credits) in credits.iter().enumerate() {
                if credits.len() > MAX_PADS {
                    return Err(format!(
                        "target {step} has more than {MAX_PADS} pad credits"
                    ));
                }
                request.push(credits.len() as u8);
                for credit in credits {
                    request.extend_from_slice(&[credit.slot, u8::from(credit.before_step)]);
                    request.extend_from_slice(&credit.amount.to_le_bytes());
                }
            }
        }

        self.write_all(&request, "send replay window")?;
        self.read_window_response(window_id, targets.len() + 1)?;

        let mut states: Vec<PhysState> = Vec::with_capacity(car_count + 1);
        for frame_index in 0..=targets.len() {
            let magic = self.read_u32("frame magic")?;
            if magic == ERROR_FRAME_MAGIC {
                let failed_index = self.read_u32("error frame index")?;
                let message = self.read_message("frame error")?;
                return Err(format!(
                    "RocketGPU worker failed at frame {failed_index}: {message}"
                ));
            }
            if magic != FRAME_MAGIC {
                return Err(self.abort_with(format!(
                    "unexpected frame magic 0x{magic:08x} at frame {frame_index}"
                )));
            }
            let index = self.read_u32("frame index")?;
            if index as usize != frame_index {
                return Err(self.abort_with(format!(
                    "RocketGPU frame index {index} does not match expected {frame_index}"
                )));
            }
            let body_count = self.read_u16("frame body count")? as usize;
            if body_count != car_count + 1 {
                return Err(self.abort_with(format!(
                    "RocketGPU frame has {body_count} bodies, expected {}",
                    car_count + 1
                )));
            }
            let bytes = self.read_bytes(body_count * FLOATS_PER_BODY * 4, "frame bodies")?;
            states.clear();
            let (chunks, _) = bytes.as_chunks::<{ FLOATS_PER_BODY * 4 }>();
            for chunk in chunks {
                let mut values = [0.0f32; FLOATS_PER_BODY];
                for (value, raw) in values.iter_mut().zip(chunk.as_chunks::<4>().0) {
                    *value = f32::from_le_bytes(*raw);
                }
                states.push(PhysState {
                    pos: Vec3A::new(values[0], values[1], values[2]),
                    rot_mat: Mat3A::from_cols(
                        Vec3A::new(values[3], values[4], values[5]),
                        Vec3A::new(values[6], values[7], values[8]),
                        Vec3A::new(values[9], values[10], values[11]),
                    ),
                    vel: Vec3A::new(values[12], values[13], values[14]),
                    ang_vel: Vec3A::new(values[15], values[16], values[17]),
                });
            }
            if let Err(error) = visit(&states) {
                self.kill_child();
                return Err(error);
            }
        }
        Ok(())
    }

    /// Send a shutdown request and check the child exit status.
    ///
    /// If the child was already killed after a callback error, this returns
    /// `Ok(())` because the failure was already reported.
    pub fn finish(mut self) -> Result<(), String> {
        if self.finished {
            self.join_drain();
            return Ok(());
        }
        let mut request = Vec::with_capacity(6);
        push_u32(&mut request, SHUTDOWN_REQUEST_MAGIC);
        push_u16(&mut request, PROTOCOL_VERSION);
        self.write_all(&request, "send worker shutdown")?;

        let magic = self.read_u32("worker shutdown magic")?;
        if magic != SHUTDOWN_RESPONSE_MAGIC {
            return Err(self.abort_with(format!("unexpected worker shutdown magic 0x{magic:08x}")));
        }
        let version = self.read_u16("worker shutdown version")?;
        if version != PROTOCOL_VERSION {
            return Err(self.abort_with(format!("unexpected worker shutdown version {version}")));
        }
        let status = self.read_u32("worker shutdown status")?;
        if status != 0 {
            let message = self.read_message("worker shutdown error")?;
            return Err(self.abort_with(format!("RocketGPU worker shutdown failed: {message}")));
        }

        self.stdin.take();
        let exit = self.child.wait();
        self.finished = true;
        self.join_drain();
        match exit {
            Ok(status) if status.success() => Ok(()),
            Ok(status) => {
                Err(self.error_with_diagnostics(format!("RocketGPU worker exited with {status}")))
            }
            Err(error) => {
                Err(self
                    .error_with_diagnostics(format!("wait for RocketGPU worker failed: {error}")))
            }
        }
    }

    fn read_ready(&mut self) -> Result<(), String> {
        let magic = self.read_u32("worker ready magic")?;
        if magic != READY_MAGIC {
            return Err(self.abort_with(format!("unexpected worker ready magic 0x{magic:08x}")));
        }
        let version = self.read_u16("worker ready version")?;
        if version != PROTOCOL_VERSION {
            return Err(self.abort_with(format!("unexpected worker protocol version {version}")));
        }
        let car_count = self.read_u16("worker ready car count")? as usize;
        if car_count != self.car_count {
            return Err(self.abort_with(format!(
                "RocketGPU worker reports {car_count} cars, expected {}",
                self.car_count
            )));
        }
        let status = self.read_u32("worker ready status")?;
        if status != 0 {
            let message = self.read_message("worker ready error")?;
            return Err(
                self.abort_with(format!("RocketGPU worker initialization failed: {message}"))
            );
        }
        Ok(())
    }

    fn read_window_response(
        &mut self,
        window_id: u32,
        expected_frames: usize,
    ) -> Result<(), String> {
        let magic = self.read_u32("window response magic")?;
        if magic != WINDOW_RESPONSE_MAGIC {
            return Err(self.abort_with(format!("unexpected window response magic 0x{magic:08x}")));
        }
        let version = self.read_u16("window response version")?;
        if version != PROTOCOL_VERSION {
            return Err(self.abort_with(format!("unexpected window response version {version}")));
        }
        let received_id = self.read_u32("window response id")?;
        if received_id != window_id {
            return Err(self.abort_with(format!(
                "RocketGPU window id {received_id} does not match {window_id}"
            )));
        }
        let status = self.read_u32("window response status")?;
        let car_count = self.read_u16("window response car count")? as usize;
        if car_count != self.car_count {
            return Err(self.abort_with(format!(
                "RocketGPU window reports {car_count} cars, expected {}",
                self.car_count
            )));
        }
        let frame_count = self.read_u32("window response frame count")? as usize;
        if status != 0 {
            let message = self.read_message("window error")?;
            return Err(format!("RocketGPU worker window error: {message}"));
        }
        if frame_count != expected_frames {
            return Err(self.abort_with(format!(
                "RocketGPU window reports {frame_count} frames, expected {expected_frames}"
            )));
        }
        Ok(())
    }

    fn write_all(&mut self, data: &[u8], what: &str) -> Result<(), String> {
        if self.stdin.is_none() {
            return Err(self.abort_with(format!("{what}: worker stdin is closed")));
        }
        let stdin = self.stdin.as_mut().expect("worker stdin is present");
        let result = stdin.write_all(data).and_then(|()| stdin.flush());
        match result {
            Ok(()) => Ok(()),
            Err(error) => Err(self.abort_with(format!("{what} failed: {error}"))),
        }
    }

    fn read_u16(&mut self, what: &str) -> Result<u16, String> {
        let mut bytes = [0u8; 2];
        match self.stdout.read_exact(&mut bytes) {
            Ok(()) => Ok(u16::from_le_bytes(bytes)),
            Err(error) => Err(self.abort_with(format!("read {what} failed: {error}"))),
        }
    }

    fn read_u32(&mut self, what: &str) -> Result<u32, String> {
        let mut bytes = [0u8; 4];
        match self.stdout.read_exact(&mut bytes) {
            Ok(()) => Ok(u32::from_le_bytes(bytes)),
            Err(error) => Err(self.abort_with(format!("read {what} failed: {error}"))),
        }
    }

    fn read_bytes(&mut self, len: usize, what: &str) -> Result<Vec<u8>, String> {
        let mut bytes = vec![0u8; len];
        match self.stdout.read_exact(&mut bytes) {
            Ok(()) => Ok(bytes),
            Err(error) => Err(self.abort_with(format!("read {what} failed: {error}"))),
        }
    }

    fn read_message(&mut self, what: &str) -> Result<String, String> {
        let len = self.read_u32(what)? as usize;
        if len > MAX_MESSAGE_BYTES {
            return Err(self.abort_with(format!("{what} is larger than {MAX_MESSAGE_BYTES}")));
        }
        let bytes = self.read_bytes(len, what)?;
        Ok(String::from_utf8_lossy(&bytes).into_owned())
    }

    fn error_with_diagnostics(&self, message: String) -> String {
        let diagnostics = self.diagnostics_text();
        if diagnostics.is_empty() {
            message
        } else {
            format!("{message} (worker stderr: {diagnostics})")
        }
    }

    fn abort_with(&mut self, message: String) -> String {
        self.kill_child();
        self.error_with_diagnostics(message)
    }

    fn kill_child(&mut self) {
        if !self.finished {
            self.stdin.take();
            let _ = self.child.kill();
            let _ = self.child.wait();
            self.finished = true;
        }
        self.join_drain();
    }

    fn diagnostics_text(&self) -> String {
        let guard = match self.diagnostics.lock() {
            Ok(guard) => guard,
            Err(poisoned) => poisoned.into_inner(),
        };
        String::from_utf8_lossy(&guard).trim().to_string()
    }

    fn join_drain(&mut self) {
        if let Some(handle) = self.stderr_thread.take() {
            let _ = handle.join();
        }
    }
}

impl Drop for Worker {
    fn drop(&mut self) {
        if !self.finished {
            self.stdin.take();
            let _ = self.child.kill();
            let _ = self.child.wait();
            self.finished = true;
        }
        self.join_drain();
    }
}

fn spawn_stderr_reader(stderr: ChildStderr, diagnostics: Arc<Mutex<Vec<u8>>>) -> JoinHandle<()> {
    thread::spawn(move || {
        let mut reader = BufReader::new(stderr);
        let mut chunk = [0u8; 4096];
        loop {
            match reader.read(&mut chunk) {
                Ok(0) => break,
                Ok(count) => {
                    let mut guard = match diagnostics.lock() {
                        Ok(guard) => guard,
                        Err(poisoned) => poisoned.into_inner(),
                    };
                    if guard.len() < DIAGNOSTIC_CAP {
                        let take = count.min(DIAGNOSTIC_CAP - guard.len());
                        guard.extend_from_slice(&chunk[..take]);
                    }
                }
                Err(error) if error.kind() == io::ErrorKind::Interrupted => continue,
                Err(_) => break,
            }
        }
    })
}

fn push_u16(out: &mut Vec<u8>, value: u16) {
    out.extend_from_slice(&value.to_le_bytes());
}

fn push_u32(out: &mut Vec<u8>, value: u32) {
    out.extend_from_slice(&value.to_le_bytes());
}

fn push_i32(out: &mut Vec<u8>, value: i32) {
    out.extend_from_slice(&value.to_le_bytes());
}

fn write_f32(out: &mut Vec<u8>, value: f32, prefix: &str, field: &str) -> Result<(), String> {
    if !value.is_finite() {
        return Err(format!("{prefix}: {field} is not finite"));
    }
    out.extend_from_slice(&value.to_le_bytes());
    Ok(())
}

fn write_vec3(out: &mut Vec<u8>, value: Vec3A, prefix: &str, field: &str) -> Result<(), String> {
    write_f32(out, value.x, prefix, field)?;
    write_f32(out, value.y, prefix, field)?;
    write_f32(out, value.z, prefix, field)
}

fn write_controls(out: &mut Vec<u8>, controls: &CarControls, prefix: &str) -> Result<(), String> {
    write_f32(out, controls.throttle, prefix, "throttle")?;
    write_f32(out, controls.steer, prefix, "steer")?;
    write_f32(out, controls.pitch, prefix, "pitch")?;
    write_f32(out, controls.yaw, prefix, "yaw")?;
    write_f32(out, controls.roll, prefix, "roll")?;
    let mut buttons = 0u8;
    if controls.jump {
        buttons |= BUTTON_JUMP;
    }
    if controls.boost {
        buttons |= BUTTON_BOOST;
    }
    if controls.handbrake {
        buttons |= BUTTON_HANDBRAKE;
    }
    out.push(buttons);
    Ok(())
}

fn write_controls_record(
    out: &mut Vec<u8>,
    controls: &ControlsRecord,
    prefix: &str,
) -> Result<(), String> {
    write_f32(out, controls.throttle, prefix, "throttle")?;
    write_f32(out, controls.steer, prefix, "steer")?;
    write_f32(out, controls.pitch, prefix, "pitch")?;
    write_f32(out, controls.yaw, prefix, "yaw")?;
    write_f32(out, controls.roll, prefix, "roll")?;
    let mut buttons = 0u8;
    if controls.jump {
        buttons |= BUTTON_JUMP;
    }
    if controls.boost {
        buttons |= BUTTON_BOOST;
    }
    if controls.handbrake {
        buttons |= BUTTON_HANDBRAKE;
    }
    out.push(buttons);
    Ok(())
}

fn write_seed_car(
    out: &mut Vec<u8>,
    slot: usize,
    car_count: usize,
    state: &CarState,
    row_car: &CarRecord,
    inv_inertia: Option<[[f32; 3]; 3]>,
) -> Result<(), String> {
    let prefix = format!("seed car {slot}");
    let mut flags = 0u32;
    if state.has_jumped {
        flags |= CAR_HAS_JUMPED;
    }
    if state.has_double_jumped {
        flags |= CAR_HAS_DOUBLE_JUMPED;
    }
    if state.has_flipped {
        flags |= CAR_HAS_FLIPPED;
    }
    if state.is_flipping {
        flags |= CAR_IS_FLIPPING;
    }
    if state.is_jumping {
        flags |= CAR_IS_JUMPING;
    }
    if state.jump_hold_broken {
        flags |= CAR_JUMP_HOLD_BROKEN;
    }
    if state.is_supersonic {
        flags |= CAR_IS_SUPERSONIC;
    }
    if state.is_boosting {
        flags |= CAR_IS_BOOSTING;
    }
    if state.is_auto_flipping {
        flags |= CAR_IS_AUTO_FLIPPING;
    }
    if state.is_demoed {
        flags |= CAR_IS_DEMOED;
    }
    if state.is_on_ground() {
        flags |= CAR_IS_ON_GROUND;
    }
    let has_world_contact = row_car.phys.has_world_contact;
    if has_world_contact {
        flags |= CAR_HAS_WORLD_CONTACT;
    }
    if state.last_extra_hit_tick.is_some() {
        flags |= CAR_SUPPRESS_EXTRA_HIT;
    }
    if inv_inertia.is_some() {
        flags |= CAR_HAS_INV_INERTIA;
    }
    push_u32(out, flags);

    write_vec3(out, state.phys.pos, &prefix, "pos")?;
    write_vec3(out, state.phys.rot_mat.x_axis, &prefix, "forward")?;
    write_vec3(out, state.phys.rot_mat.y_axis, &prefix, "right")?;
    write_vec3(out, state.phys.rot_mat.z_axis, &prefix, "up")?;
    write_vec3(out, state.phys.vel, &prefix, "vel")?;
    write_vec3(out, state.phys.ang_vel, &prefix, "ang_vel")?;
    write_controls(out, &state.controls, &prefix)?;
    write_vec3(out, state.flip_rel_torque, &prefix, "flip_rel_torque")?;
    push_u32(out, state.jump_ticks);
    write_f32(out, state.flip_time, &prefix, "flip_time")?;
    write_f32(out, state.air_time, &prefix, "air_time")?;
    write_f32(
        out,
        state.air_time_since_jump,
        &prefix,
        "air_time_since_jump",
    )?;
    write_f32(out, state.boost, &prefix, "boost")?;
    write_f32(out, state.handbrake_val, &prefix, "handbrake_val")?;
    write_f32(
        out,
        state.supersonic_grace_timer,
        &prefix,
        "supersonic_grace_timer",
    )?;
    write_f32(out, state.time_since_boosted, &prefix, "time_since_boosted")?;
    write_f32(out, state.boosting_time, &prefix, "boosting_time")?;
    write_f32(out, state.auto_flip_timer, &prefix, "auto_flip_timer")?;
    write_f32(
        out,
        state.auto_flip_torque_scale,
        &prefix,
        "auto_flip_torque_scale",
    )?;
    write_f32(
        out,
        state.bump_cooldown_timer,
        &prefix,
        "bump_cooldown_timer",
    )?;
    let victim = match state.bump_cooldown_victim {
        Some(victim) if victim < car_count => victim as i32,
        Some(victim) => {
            return Err(format!(
                "{prefix}: bump cooldown victim slot {victim} is out of range"
            ));
        }
        None => -1,
    };
    push_i32(out, victim);
    write_f32(out, state.demo_respawn_timer, &prefix, "demo_respawn_timer")?;

    if has_world_contact {
        write_vec3(
            out,
            row_car.phys.world_contact_normal.into(),
            &prefix,
            "world_contact_normal",
        )?;
    }

    // The seed always carries the full contact set. A false bit means no
    // contact, not missing evidence; the worker treats all four bits as
    // authoritative.
    let wheel_contacts = state.wheels_with_contact();
    for wheel in 0..4 {
        let has_contact = wheel_contacts[wheel].is_some();
        out.push(u8::from(has_contact));
        let normal = if has_contact {
            Vec3A::from(row_car.wheels[wheel].contact_normal)
        } else {
            Vec3A::ZERO
        };
        write_vec3(out, normal, &prefix, "wheel_contact_normal")?;
    }

    if let Some(rows) = inv_inertia {
        for row in rows {
            for value in row {
                write_f32(out, value, &prefix, "inv_inertia_world")?;
            }
        }
    }
    Ok(())
}

fn write_seed_ball(out: &mut Vec<u8>, seed: &ReplaySeed<'_>) -> Result<(), String> {
    let ball = &seed.ball;
    let ext = seed
        .row
        .replay_state
        .as_ref()
        .and_then(|row| row.ball.as_ref());

    let from_state = || -> Result<(bool, u32, f32), String> {
        let activation = match ball.activation_state {
            ActivationState::Active => 1,
            ActivationState::Sleeping => 2,
            ActivationState::WantsDeactivation => 3,
            ActivationState::DisableSimulation => {
                return Err(
                    "seed ball uses DisableSimulation, which RLPR v12 does not encode".to_string(),
                );
            }
        };
        let has_sleep = !matches!(ball.activation_state, ActivationState::Active)
            || ball.deactivation_time != 0.0;
        Ok((has_sleep, activation, ball.deactivation_time))
    };

    let (has_sleep, activation, deactivation) = match ext {
        Some(ext) if ext.activation_state.is_some() || ext.deactivation_time_s.is_some() => (
            true,
            ext.activation_state.unwrap_or(1),
            ext.deactivation_time_s.unwrap_or(0.0),
        ),
        _ => from_state()?,
    };
    if has_sleep && !(1..=3).contains(&activation) {
        return Err(format!(
            "seed ball activation state {activation} is not 1, 2, or 3"
        ));
    }

    let mut flags = 0u32;
    if has_sleep {
        flags |= BALL_HAS_SLEEP;
    }
    let inv_inertia = ext.and_then(|ext| ext.inv_inertia_world);
    if inv_inertia.is_some() {
        flags |= BALL_HAS_INV_INERTIA;
    }
    push_u32(out, flags);
    write_vec3(out, ball.phys.pos, "seed ball", "pos")?;
    write_vec3(out, ball.phys.rot_mat.x_axis, "seed ball", "forward")?;
    write_vec3(out, ball.phys.rot_mat.y_axis, "seed ball", "right")?;
    write_vec3(out, ball.phys.rot_mat.z_axis, "seed ball", "up")?;
    write_vec3(out, ball.phys.vel, "seed ball", "vel")?;
    write_vec3(out, ball.phys.ang_vel, "seed ball", "ang_vel")?;
    if has_sleep {
        push_u32(out, activation);
        if !deactivation.is_finite() || deactivation < 0.0 {
            return Err(format!(
                "seed ball deactivation time {deactivation} is not a finite nonnegative value"
            ));
        }
        out.extend_from_slice(&deactivation.to_le_bytes());
    }
    if let Some(rows) = inv_inertia {
        for row in rows {
            for value in row {
                write_f32(out, value, "seed ball", "inv_inertia_world")?;
            }
        }
    }
    Ok(())
}

fn write_pads(out: &mut Vec<u8>, pads: &[(Vec3A, f32)]) -> Result<(), String> {
    for (index, (position, cooldown)) in pads.iter().enumerate() {
        let prefix = format!("pad {index}");
        write_vec3(out, *position, &prefix, "position")?;
        if !cooldown.is_finite() || *cooldown < 0.0 {
            return Err(format!(
                "{prefix}: cooldown {cooldown} is not a finite nonnegative value"
            ));
        }
        out.extend_from_slice(&cooldown.to_le_bytes());
    }
    Ok(())
}

fn write_targets(
    out: &mut Vec<u8>,
    targets: &[&TickRecord],
    car_count: usize,
    car_mask: u16,
) -> Result<(), String> {
    for (target_index, target) in targets.iter().enumerate() {
        if target.car_records.len() < car_count {
            return Err(format!(
                "target {target_index} has {} car records, expected at least {car_count}",
                target.car_records.len()
            ));
        }
        for (slot, target_car) in target.car_records.iter().take(car_count).enumerate() {
            let seed_available = (car_mask & (1u16 << slot)) != 0;
            let target_available = target_car.is_available();
            if seed_available != target_available {
                return Err(format!(
                    "target {target_index} changes availability at slot {slot}; start a new window"
                ));
            }
            if !seed_available {
                continue;
            }
            let prefix = format!("target {target_index} car {slot}");
            write_controls_record(out, &target_car.prev_controls, &prefix)?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use std::path::PathBuf;

    use rocketsim::BallState;
    use rocketsim_test::rlpr::cpp_records::VecRecord;

    use super::*;
    use crate::common::restore_test_tick;

    const SKIP_MESSAGE: &str =
        "skip: set RLPR_ROCKETGPU_WORKER to run the RocketGPU seed regression";

    fn worker_and_meshes() -> Option<(PathBuf, PathBuf)> {
        let worker = std::env::var_os("RLPR_ROCKETGPU_WORKER")?;
        let mesh_dir = std::env::var_os("RLPR_MESH_DIR")
            .map(PathBuf::from)
            .unwrap_or_else(|| {
                PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../collision_meshes")
            });
        Some((PathBuf::from(worker), mesh_dir))
    }

    /// Start one worker for the seed regressions, or print the skip message
    /// when the opt-in variable is unset.
    fn start_worker() -> Option<Worker> {
        let Some((worker_exe, mesh_dir)) = worker_and_meshes() else {
            eprintln!("{SKIP_MESSAGE}");
            return None;
        };
        Some(
            Worker::start(&worker_exe, &mesh_dir, &[0], &[Team::Blue], 0.5)
                .expect("start RocketGPU worker"),
        )
    }

    /// Build a one-car seed whose recorded row is `tick`.
    fn seed_for(tick: &TickRecord, prior_jump: bool) -> ReplaySeed<'_> {
        ReplaySeed {
            cars: vec![seed_car(tick, prior_jump)],
            ball: BallState::DEFAULT,
            pads: Vec::new(),
            kickoff_car_order: None,
            row: tick,
        }
    }

    /// A seed at timer zero with no ground or wheel contact.
    fn airborne_seed_tick(prior_jump: bool) -> TickRecord {
        let mut tick =
            restore_test_tick(0, Vec3A::new(0.0, 0.0, 500.0), Vec3A::new(0.0, 0.0, 93.15));
        let car = &mut tick.car_records[0];
        car.is_on_ground = false;
        car.prev_controls.jump = prior_jump;
        for wheel in &mut car.wheels {
            wheel.has_contact = false;
        }
        tick
    }

    fn jump_seed_tick(active_jump: bool, prior_jump: bool) -> TickRecord {
        let mut tick = airborne_seed_tick(prior_jump);
        let car = &mut tick.car_records[0];
        car.is_jumping = active_jump;
        car.has_jumped = active_jump;
        car.jump_time = 0.0;
        car.flip_time = 0.0;
        tick
    }

    fn flip_seed_tick(active_flip: bool, prior_jump: bool) -> TickRecord {
        let mut tick = airborne_seed_tick(prior_jump);
        let car = &mut tick.car_records[0];
        car.is_flipping = active_flip;
        car.has_flip = active_flip;
        car.flip_time = 0.0;
        car.flip_rel_torque = if active_flip {
            VecRecord::new(0.0, 1.0, 0.0)
        } else {
            VecRecord::new(0.0, 0.0, 0.0)
        };
        tick
    }

    fn seed_car(tick: &TickRecord, prior_jump: bool) -> CarState {
        let mut state = CarState::from(tick.car_records[0]);
        let mut prior = CarControls::DEFAULT;
        prior.jump = prior_jump;
        state.controls = prior;
        state.set_prev_controls(prior);
        state
    }

    fn target_tick(next_jump: bool) -> TickRecord {
        let mut tick = restore_test_tick(1, Vec3A::ZERO, Vec3A::new(0.0, 0.0, 93.15));
        tick.car_records[0].prev_controls.jump = next_jump;
        tick
    }

    fn near_ground_seed_tick(wheel_contacts: [bool; 4]) -> TickRecord {
        let mut tick =
            restore_test_tick(0, Vec3A::new(0.0, 0.0, 25.0), Vec3A::new(0.0, 0.0, 500.0));
        let car = &mut tick.car_records[0];
        car.is_on_ground = false;
        car.phys.lin_vel = VecRecord::new(0.0, 0.0, -223.81863);
        for (wheel, has_contact) in car.wheels.iter_mut().zip(wheel_contacts) {
            wheel.has_contact = has_contact;
            wheel.contact_normal = VecRecord::new(0.0, 0.0, 1.0);
        }
        tick
    }

    fn first_step(worker: &mut Worker, seed: &ReplaySeed<'_>, target: &TickRecord) -> PhysState {
        let mut states = Vec::new();
        worker
            .replay_window(seed, &[target], None, |visit| {
                states.push(visit.to_vec());
                Ok(())
            })
            .expect("RocketGPU window");
        assert_eq!(states.len(), 2, "seed frame and one target frame");
        states[1][0]
    }

    /// Step the active and idle seeds once with a held next jump and once with
    /// a released next jump. `check` receives both results for each case.
    fn check_held_and_released(
        worker: &mut Worker,
        active_seed: &ReplaySeed<'_>,
        idle_seed: &ReplaySeed<'_>,
        mut check: impl FnMut(bool, PhysState, PhysState),
    ) {
        for next_jump in [true, false] {
            let target = target_tick(next_jump);
            let active = first_step(worker, active_seed, &target);
            let idle = first_step(worker, idle_seed, &target);
            check(next_jump, active, idle);
        }
    }

    #[test]
    fn consumes_recorded_pad_credit_at_the_requested_step() {
        let Some(mut worker) = start_worker() else {
            return;
        };
        let tick = airborne_seed_tick(false);
        let seed = seed_for(&tick, false);
        let mut target = target_tick(false);
        target.car_records[0].prev_controls.boost = true;
        let idle = first_step(&mut worker, &seed, &target);
        for before_step in [false, true] {
            let credit = PadCredit {
                slot: 0,
                amount: 0.12,
                before_step,
            };
            let mut speeds = Vec::new();
            worker
                .replay_window(
                    &seed,
                    &[&target, &target],
                    Some(&[vec![credit], vec![]]),
                    |state| {
                        speeds.push(state[0].vel.x);
                        Ok(())
                    },
                )
                .unwrap();
            if before_step {
                assert!(speeds[1] > idle.vel.x + 1.0);
            } else {
                assert_eq!(speeds[1].to_bits(), idle.vel.x.to_bits());
            }
            assert!(speeds[2] > idle.vel.x + 1.0);
        }
        worker.finish().expect("stop RocketGPU worker");
    }

    /// A captured active jump at timer zero must survive the seed import for a
    /// held next jump and for a released next jump. The idle seed is the same
    /// state without the active jump. Only the active seed applies the jump
    /// hold, so its first step reaches a larger vertical velocity.
    #[test]
    fn seed_keeps_active_jump_at_timer_zero() {
        let Some(mut worker) = start_worker() else {
            return;
        };

        let active_tick = jump_seed_tick(true, true);
        let idle_tick = jump_seed_tick(false, true);
        let active_seed = seed_for(&active_tick, true);
        let idle_seed = seed_for(&idle_tick, true);

        check_held_and_released(
            &mut worker,
            &active_seed,
            &idle_seed,
            |next_jump, active, idle| {
                assert!(
                    active.vel.z > idle.vel.z + 1.0,
                    "next_jump={next_jump}: the captured active jump was cleared at import: \
                     active vel.z={} idle vel.z={}",
                    active.vel.z,
                    idle.vel.z
                );
            },
        );
        worker.finish().expect("stop RocketGPU worker");
    }

    /// The flip branch uses the same `controls.jump` start heuristic. A
    /// captured active flip at timer zero must also survive the seed import
    /// for a held next jump and for a released next jump. Only the active seed
    /// applies the flip torque.
    #[test]
    fn seed_keeps_active_flip_at_timer_zero() {
        let Some(mut worker) = start_worker() else {
            return;
        };

        let active_tick = flip_seed_tick(true, true);
        let idle_tick = flip_seed_tick(false, true);
        let mut active_seed = seed_for(&active_tick, true);
        active_seed.cars[0].has_flipped = true;
        let idle_seed = seed_for(&idle_tick, true);

        check_held_and_released(
            &mut worker,
            &active_seed,
            &idle_seed,
            |next_jump, active, idle| {
                let delta = (active.ang_vel - idle.ang_vel).length();
                assert!(
                    delta > 0.1,
                    "next_jump={next_jump}: the captured active flip was cleared at import: \
                     active ang_vel={:?} idle ang_vel={:?}",
                    active.ang_vel,
                    idle.ang_vel
                );
            },
        );
        worker.finish().expect("stop RocketGPU worker");
    }

    /// A captured wheel set with no contact is authoritative. The seed pose is
    /// near the floor, so RocketGPU could infer a prior contact from the seed
    /// pose. It must use the captured empty set instead. A seed with one
    /// recorded contact keeps the sticky force, so its first step has the
    /// lower z velocity.
    #[test]
    fn seed_treats_empty_wheel_set_as_authoritative() {
        let Some(mut worker) = start_worker() else {
            return;
        };

        let empty_tick = near_ground_seed_tick([false; 4]);
        let contact_tick = near_ground_seed_tick([false, false, true, false]);
        let empty_seed = seed_for(&empty_tick, false);
        let contact_seed = seed_for(&contact_tick, false);
        let target = target_tick(false);
        let empty = first_step(&mut worker, &empty_seed, &target);
        let contact = first_step(&mut worker, &contact_seed, &target);
        assert!(
            empty.vel.z > contact.vel.z + 0.5,
            "the empty wheel set was read as unknown and synthesized a prior contact: \
             empty vel.z={} contact vel.z={}",
            empty.vel.z,
            contact.vel.z
        );
        worker.finish().expect("stop RocketGPU worker");
    }
}
