// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Pure `#![no_std]`, zero-allocation MCU wire trunk responder state machine.
//!
//! Shared between bare-metal `firmware/bbpilot` (`ARK FPV` `UART7` `RTS`/`CTS` DMA trunk) and
//! deterministic host `tokio::io::duplex` loopback harnesses (`crates/bbnav`) so byte-stream
//! framing, hardware UART error poisoning, `crc_error_count` vs `schema_mismatch_count`
//! accounting, echo-loopback rejection, `Hello` handshakes, command sequence checking, and
//! priority `Pong` (`t2_mcu_rx_us` / `t3_mcu_tx_us`) serialization share one implementation.

use crate::clock_sync::DEFAULT_MAX_SYNC_AGE_US;
use crate::frame::{
    CompanionFrameDecoder, DecodeError, EncodeError, MAX_COBS_BODY_LEN, encode_mcu_frame,
};
use crate::{
    ArmRequestFrame, CompanionCommand, CompanionFrame, HelloFrame, JointTelemetry, McuFrame,
    McuTelemetry, ParamSnapshot, PingFrame, PongFrame, seq_is_newer,
};

/// Bounded sent-`Pong` history capacity inside [`McuTrunkEndpoint`], sized to cover the
/// `1_000_000 us` (`1 s`) match window at the supported `40 Hz` (`25 ms`) ping cadence plus
/// in-flight replies while failing closed on eviction.
const SENT_PONG_HISTORY_CAP: usize = 48;

/// Default board-to-board trunk baud rate (`921,600` bps).
///
/// On `STM32H743` (`120 MHz` `APB1`), `120_000_000 / 130 = 923,076.9` bps (`+0.16%` baud error),
/// portable out-of-the-box across Linux companion UARTs and POSIX USB-UART bench adapters.
pub const DEFAULT_TRUNK_BAUD: u32 = 921_600;

/// Minimum supported companion trunk baud rate (`921,600` bps).
pub const MIN_TRUNK_BAUD: u32 = 921_600;

/// Maximum supported companion trunk baud rate (`3,000,000` bps; exact `/40` divider on `120 MHz` `APB1`).
pub const MAX_TRUNK_BAUD: u32 = 3_000_000;

/// Default bounded capacity of in-flight `Ping` observations awaiting `Pong` TX dispatch.
pub const DEFAULT_PENDING_PONGS: usize = 8;

/// Periodic `HelloFrame` broadcast cadence (`1_000_000 us` = `1 Hz`).
pub const DEFAULT_HELLO_INTERVAL_US: u64 = 1_000_000;

/// Companion silence threshold (`200_000 us` = `200 ms`) after which `last_cmd_seq` resets cleanly.
pub const SESSION_SEQ_RESET_US: u64 = 200_000;

/// Default startup deadline (`2_000 us` = `2 ms`) for bounded hardware boot-entropy collection.
pub const BOOT_ENTROPY_DEADLINE_US: u64 = 2_000;

/// Default hard poll-iteration ceiling (`4_096` polls) so boot-entropy collection terminates
/// deterministically even if the monotonic clock source itself stalls.
pub const BOOT_ENTROPY_MAX_POLLS: u32 = 4_096;

/// Maximum recoverable hardware seed/clock conditioning resets (`3`) allowed within a single
/// [`collect_bounded_boot_entropy`] acquisition before failing with [`BootEntropyError::HardwareFault`].
pub const BOOT_ENTROPY_MAX_RESETS: u32 = 3;

/// Instantaneous status snapshot returned by a non-blocking [`BootEntropySource::poll_word`] read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BootEntropyPoll {
    /// Source is still conditioning/generating its next 32-bit word (`DRDY == 0`, no fault).
    NotReady,
    /// Fresh 32-bit random word read from the hardware data register (`DRDY == 1`, no fault).
    Ready(u32),
    /// Seed or clock conditioning fault asserted by the hardware generator.
    HardwareFault,
}

/// Bounded failure reason returned by [`collect_bounded_boot_entropy`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BootEntropyError {
    /// Elapsed time exceeded `deadline_us` or `max_polls` was exhausted before collecting entropy.
    DeadlineExceeded,
    /// Persistent hardware seed/clock fault exceeded [`BOOT_ENTROPY_MAX_RESETS`].
    HardwareFault,
    /// Hardware generator emitted an all-zero word or two consecutive identical 32-bit words.
    StuckOutput,
}

/// Non-blocking register-level interface for bounded boot-time hardware entropy collection.
///
/// Every method MUST return immediately without internal busy-wait loops so
/// [`collect_bounded_boot_entropy`] bounds dedicated oscillator startup, peripheral enable, fault
/// recovery, and readout against both `deadline_us` and `max_polls`, and gates both the peripheral
/// and its dedicated oscillator off on every exit path.
pub trait BootEntropySource {
    /// Current monotonic timestamp in microseconds.
    fn now_us(&mut self) -> u64;
    /// Starts the dedicated entropy oscillator (if separate from the system clock) without polling
    /// for readiness.
    fn start_oscillator(&mut self);
    /// Performs a single non-blocking check of dedicated entropy oscillator readiness.
    fn is_oscillator_ready(&mut self) -> bool;
    /// Selects the entropy kernel clock and enables the peripheral clock and random generator
    /// without polling for readiness (invoked once after [`Self::is_oscillator_ready`] returns `true`).
    fn enable(&mut self);
    /// Clears latched fault flags and restarts conditioning without polling for readiness.
    fn reset(&mut self);
    /// Performs a single non-blocking status and data-register read.
    fn poll_word(&mut self) -> BootEntropyPoll;
    /// Disables the random generator, gates off its peripheral clock, and stops the dedicated
    /// entropy oscillator.
    fn disable(&mut self);
}

/// Collects two conditioned, non-zero, continuous-test-checked 32-bit hardware random words within
/// `deadline_us` and `max_polls`, bounding dedicated oscillator readiness before peripheral enable,
/// discarding the initial post-enable/post-reset conditioning word, verifying completion time on
/// the final sample, and gating the source off via [`BootEntropySource::disable`] on every return path.
pub fn collect_bounded_boot_entropy<S: BootEntropySource>(
    source: &mut S,
    deadline_us: u64,
    max_polls: u32,
) -> Result<[u32; 2], BootEntropyError> {
    let start_us = source.now_us();
    source.start_oscillator();

    let mut osc_enabled_rng = false;
    let mut resets: u32 = 0;
    let mut prev_seed_word: Option<u32> = None;
    let mut first_out: Option<u32> = None;
    let mut result: Result<[u32; 2], BootEntropyError> = Err(BootEntropyError::DeadlineExceeded);

    for _ in 0..max_polls {
        if source.now_us().saturating_sub(start_us) > deadline_us {
            break;
        }
        if !osc_enabled_rng {
            if !source.is_oscillator_ready() {
                continue;
            }
            if source.now_us().saturating_sub(start_us) > deadline_us {
                break;
            }
            source.enable();
            osc_enabled_rng = true;
        }
        match source.poll_word() {
            BootEntropyPoll::NotReady => {}
            BootEntropyPoll::HardwareFault => {
                if resets >= BOOT_ENTROPY_MAX_RESETS {
                    result = Err(BootEntropyError::HardwareFault);
                    break;
                }
                resets += 1;
                prev_seed_word = None;
                first_out = None;
                source.reset();
            }
            BootEntropyPoll::Ready(word) => {
                if word == 0 {
                    result = Err(BootEntropyError::StuckOutput);
                    break;
                }
                match prev_seed_word {
                    None => {
                        prev_seed_word = Some(word);
                    }
                    Some(prev) => {
                        if word == prev {
                            result = Err(BootEntropyError::StuckOutput);
                            break;
                        }
                        prev_seed_word = Some(word);
                        match first_out {
                            None => first_out = Some(word),
                            Some(w0) => {
                                if source.now_us().saturating_sub(start_us) <= deadline_us {
                                    result = Ok([w0, word]);
                                }
                                break;
                            }
                        }
                    }
                }
            }
        }
    }

    source.disable();
    result
}

/// Validates that `baud` lies within `[MIN_TRUNK_BAUD, MAX_TRUNK_BAUD]` (`921_600..=3_000_000`).
#[inline]
#[must_use]
pub const fn is_valid_trunk_baud(baud: u32) -> bool {
    baud >= MIN_TRUNK_BAUD && baud <= MAX_TRUNK_BAUD
}

#[inline]
const fn fmix32(mut h: u32) -> u32 {
    h ^= h >> 16;
    h = h.wrapping_mul(0x85EB_CA6B);
    h ^= h >> 13;
    h = h.wrapping_mul(0xC2B2_AE35);
    h ^= h >> 16;
    h
}

/// Derives a non-zero 32-bit `HelloFrame::session_nonce` by avalanche-mixing
/// [`crate::WIRE_SCHEMA_HASH`] with caller-supplied per-boot entropy words.
#[must_use]
pub const fn derive_boot_session_nonce(entropy_words: &[u32]) -> u32 {
    let mut acc = crate::WIRE_SCHEMA_HASH ^ 0x9E37_79B9;
    let mut rest = entropy_words;
    while let [word, tail @ ..] = rest {
        acc = fmix32(acc ^ *word);
        rest = tail;
    }
    let out = fmix32(acc ^ (entropy_words.len() as u32));
    if out == 0 { 1 } else { out }
}

/// Summary of a single byte chunk ingested by [`McuTrunkEndpoint::ingest_rx_bytes`].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct TrunkRxStep {
    /// Latest fresh, strictly advancing [`CompanionCommand`] accepted in this chunk, stamped with `(rx_mcu_us, cmd)`.
    ///
    /// This is the **sole** signal that refreshes `CommandMux`'s `200 ms` companion command-stream liveness.
    pub latest_command: Option<(u64, CompanionCommand)>,
    /// Latest session-matched, sequence-advancing one-shot [`ArmRequestFrame`] accepted in this chunk,
    /// stamped with `(rx_mcu_us, req)`. Never refreshes [`Self::latest_command`].
    pub latest_arm_request: Option<(u64, ArmRequestFrame)>,
    /// Monotonic MCU RX timestamp (`rx_mcu_us`) of the latest accepted companion transport frame
    /// (`Ping`, `Hello`, fresh advancing `CompanionCommand`, or advancing `ArmRequest`) in this chunk
    /// for link diagnostics.
    ///
    /// Never wire this field to `CommandMux` authority liveness: `Ping`, `Hello`, and `ArmRequest`
    /// MUST NOT sustain `CommandMux` when a command producer dies.
    pub latest_transport_rx_mcu_us: Option<u64>,
    /// Number of accepted [`CompanionFrame`] packets (`Ping`, `Hello`, advancing `Command`, or advancing `ArmRequest`) in this chunk.
    pub valid_frames: u32,
    /// Number of `Ping` frames queued for priority `Pong` reply in this chunk.
    pub pongs_queued: u32,
    /// Number of companion `Hello` frames decoded in this chunk.
    pub hellos_received: u32,
    /// Number of replayed or out-of-order `CompanionCommand` frames ignored in this chunk.
    pub replayed_commands: u32,
    /// Number of stale-sequence `ArmRequestFrame` packets ignored in this chunk.
    pub replayed_arm_requests: u32,
    /// Number of corrupted, overflowed, or empty frames rejected in this chunk (`crc_error_count`).
    pub decode_errors: u32,
    /// Number of pre-deserialize version, schema, or wrong-direction frames rejected in this chunk (`schema_mismatch_count`).
    pub schema_mismatches: u32,
}

/// Captured `Ping` observation awaiting `Pong` serialization at actual TX dispatch time (`t3`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct PendingPongSlot {
    ping_seq: u32,
    t1_companion_tx_us: u64,
    t2_mcu_rx_us: u64,
}

/// Zero-allocation `#![no_std]` MCU companion-trunk state machine.
#[derive(Debug)]
pub struct McuTrunkEndpoint<const MAX_PONGS: usize = DEFAULT_PENDING_PONGS> {
    decoder: CompanionFrameDecoder<MAX_COBS_BODY_LEN>,
    poisoned_until_delimiter: bool,
    pending_pongs: [Option<PendingPongSlot>; MAX_PONGS],
    pong_head: usize,
    pong_len: usize,
    sent_pongs: [Option<(u32, u64)>; SENT_PONG_HISTORY_CAP],
    sent_pong_head: usize,
    session_nonce: u32,
    hello_pending: bool,
    last_hello_tx_mcu_us: Option<u64>,
    param_snapshot: Option<ParamSnapshot>,
    param_snapshot_pending: bool,
    peer_hello: Option<HelloFrame>,
    last_companion_rx_mcu_us: Option<u64>,
    last_cmd_seq: Option<u32>,
    last_arm_seq: Option<u32>,
    rx_frames_ok: u32,
    crc_error_count: u32,
    schema_mismatch_count: u32,
    wrong_direction_count: u32,
    rx_overflows: u32,
    replayed_commands: u32,
    replayed_arm_requests: u32,
}

impl<const MAX_PONGS: usize> Default for McuTrunkEndpoint<MAX_PONGS> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const MAX_PONGS: usize> McuTrunkEndpoint<MAX_PONGS> {
    #[must_use]
    pub const fn new() -> Self {
        Self::with_session_nonce(1)
    }

    #[must_use]
    pub const fn with_session_nonce(session_nonce: u32) -> Self {
        const {
            assert!(MAX_PONGS > 0, "MAX_PONGS must be >= 1");
        }
        Self {
            decoder: CompanionFrameDecoder::new(),
            poisoned_until_delimiter: false,
            pending_pongs: [None; MAX_PONGS],
            pong_head: 0,
            pong_len: 0,
            sent_pongs: [None; SENT_PONG_HISTORY_CAP],
            sent_pong_head: 0,
            session_nonce: if session_nonce == 0 { 1 } else { session_nonce },
            hello_pending: true,
            last_hello_tx_mcu_us: None,
            param_snapshot: None,
            param_snapshot_pending: false,
            peer_hello: None,
            last_companion_rx_mcu_us: None,
            last_cmd_seq: None,
            last_arm_seq: None,
            rx_frames_ok: 0,
            crc_error_count: 0,
            schema_mismatch_count: 0,
            wrong_direction_count: 0,
            rx_overflows: 0,
            replayed_commands: 0,
            replayed_arm_requests: 0,
        }
    }

    fn clear_sent_pongs(&mut self) {
        self.sent_pongs.fill(None);
        self.sent_pong_head = 0;
    }

    fn record_sent_pong(&mut self, ping_seq: u32, t3_mcu_tx_us: u64) {
        self.sent_pongs[self.sent_pong_head] = Some((ping_seq, t3_mcu_tx_us));
        self.sent_pong_head = (self.sent_pong_head + 1) % SENT_PONG_HISTORY_CAP;
    }

    /// Resets decoder state in place, queues a fresh startup `HelloFrame` with an incremented
    /// non-zero `session_nonce`, and clears pending/sent `Pong`, arm-sequence, and counter state.
    pub fn reset(&mut self) {
        let next_nonce = self.session_nonce.wrapping_add(1);
        self.decoder.reset();
        self.poisoned_until_delimiter = false;
        self.pending_pongs.fill(None);
        self.pong_head = 0;
        self.pong_len = 0;
        self.clear_sent_pongs();
        self.session_nonce = if next_nonce == 0 { 1 } else { next_nonce };
        self.hello_pending = true;
        self.last_hello_tx_mcu_us = None;
        self.param_snapshot_pending = false;
        self.peer_hello = None;
        self.last_companion_rx_mcu_us = None;
        self.last_cmd_seq = None;
        self.last_arm_seq = None;
        self.rx_frames_ok = 0;
        self.crc_error_count = 0;
        self.schema_mismatch_count = 0;
        self.wrong_direction_count = 0;
        self.rx_overflows = 0;
        self.replayed_commands = 0;
        self.replayed_arm_requests = 0;
    }

    /// Reseeds this endpoint's boot/session nonce, clearing any prior command sequence, arm
    /// sequence, and sent-`Pong` history and queueing an immediate [`HelloFrame`] announcement.
    pub fn reseed_session_nonce(&mut self, session_nonce: u32) {
        self.session_nonce = if session_nonce == 0 { 1 } else { session_nonce };
        self.last_cmd_seq = None;
        self.last_arm_seq = None;
        self.clear_sent_pongs();
        self.hello_pending = true;
        self.param_snapshot_pending = false;
    }

    /// Configures or updates the read-only [`ParamSnapshot`] queued after the next `Hello` or on
    /// change (coalescing into the single pending send slot and stamping `self.session_nonce` once
    /// at transmission).
    pub fn set_param_snapshot(&mut self, snapshot: ParamSnapshot) {
        let changed = self
            .param_snapshot
            .as_ref()
            .is_none_or(|prev| !prev.content_eq(&snapshot));
        self.param_snapshot = Some(snapshot);
        if changed {
            self.param_snapshot_pending = true;
        }
    }

    /// Returns `true` when a [`ParamSnapshot`] awaits TX serialization behind `Pong` and `Hello`.
    #[inline]
    #[must_use]
    pub const fn has_pending_param_snapshot(&self) -> bool {
        self.param_snapshot_pending && self.param_snapshot.is_some()
    }

    /// Latest accepted one-shot arm-request sequence number in this MCU boot, advertised in
    /// outbound [`HelloFrame::last_arm_seq`].
    #[inline]
    #[must_use]
    pub const fn last_arm_seq(&self) -> Option<u32> {
        self.last_arm_seq
    }

    /// Cumulative stale-sequence `ArmRequestFrame` packets ignored since boot/reset.
    #[inline]
    #[must_use]
    pub const fn replayed_arm_requests(&self) -> u32 {
        self.replayed_arm_requests
    }

    /// Returns `true` iff `(sync_ping_seq, sync_t3_mcu_us)` matches a current-session `Pong` still
    /// present in this endpoint's bounded sent-`Pong` history and `sync_t3_mcu_us` is not ahead of
    /// `now_mcu_us` and aged at most [`DEFAULT_MAX_SYNC_AGE_US`] (`1_000_000 us`).
    ///
    /// Note: this verifies MCU current-session echo membership and age (failing closed on eviction
    /// or session reset); only the companion checks `Pong` receipt and RTT.
    #[must_use]
    pub fn matches_recent_sent_pong(
        &self,
        now_mcu_us: u64,
        sync_ping_seq: u32,
        sync_t3_mcu_us: u64,
    ) -> bool {
        if now_mcu_us < sync_t3_mcu_us || now_mcu_us - sync_t3_mcu_us > DEFAULT_MAX_SYNC_AGE_US {
            return false;
        }
        self.sent_pongs
            .contains(&Some((sync_ping_seq, sync_t3_mcu_us)))
    }

    /// Local MCU boot/session nonce advertised in outbound [`HelloFrame`] packets.
    #[inline]
    #[must_use]
    pub const fn session_nonce(&self) -> u32 {
        self.session_nonce
    }

    /// Latest [`HelloFrame`] received from the companion peer, if any.
    #[inline]
    #[must_use]
    pub const fn peer_hello(&self) -> Option<HelloFrame> {
        self.peer_hello
    }

    /// Cumulative accepted [`CompanionFrame`] packets (`Ping`, `Hello`, or fresh `Command`) since boot/reset.
    #[inline]
    #[must_use]
    pub const fn rx_frames_ok(&self) -> u32 {
        self.rx_frames_ok
    }

    /// Cumulative wire/COBS/`CRC-32C`/overflow and hardware RX transport errors since boot/reset.
    #[inline]
    #[must_use]
    pub const fn crc_error_count(&self) -> u32 {
        self.crc_error_count
    }

    /// Cumulative pre-deserialize version, schema, or wrong-direction rejections since boot/reset.
    #[inline]
    #[must_use]
    pub const fn schema_mismatch_count(&self) -> u32 {
        self.schema_mismatch_count
    }

    /// Cumulative wrong-direction rejections (e.g. echoed MCU-originated frames) since boot/reset.
    #[inline]
    #[must_use]
    pub const fn wrong_direction_count(&self) -> u32 {
        self.wrong_direction_count
    }

    /// Cumulative oversized COBS bursts (`DecodeError::FrameOverflow`) since boot/reset.
    #[inline]
    #[must_use]
    pub const fn rx_overflows(&self) -> u32 {
        self.rx_overflows
    }

    /// Cumulative replayed or out-of-order `CompanionCommand` frames ignored since boot/reset.
    #[inline]
    #[must_use]
    pub const fn replayed_commands(&self) -> u32 {
        self.replayed_commands
    }

    /// Number of queued `Ping` observations awaiting `Pong` TX serialization.
    #[inline]
    #[must_use]
    pub const fn pending_pong_count(&self) -> usize {
        self.pong_len
    }

    /// Returns `true` when at least one `Ping` awaits `Pong` transmission.
    #[inline]
    #[must_use]
    pub const fn has_pending_pong(&self) -> bool {
        self.pong_len > 0
    }

    /// Returns `true` when an immediate startup or handshake-reply `HelloFrame` awaits TX.
    #[inline]
    #[must_use]
    pub const fn has_pending_hello(&self) -> bool {
        self.hello_pending
    }

    /// Returns `true` when either an immediate `HelloFrame` is pending or `>= 1_000_000 us`
    /// (`1 Hz`) has elapsed since the previous `HelloFrame` transmission.
    #[inline]
    #[must_use]
    pub const fn is_hello_due(&self, tx_mcu_us: u64) -> bool {
        self.hello_pending
            || match self.last_hello_tx_mcu_us {
                Some(last_tx_us) => {
                    tx_mcu_us.saturating_sub(last_tx_us) >= DEFAULT_HELLO_INTERVAL_US
                }
                None => false,
            }
    }

    /// Records a hardware RX transport error (`Overrun`, `Framing`, `Noise`, `Parity`).
    ///
    /// Increments `crc_error_count` immediately, resets partial decoder bytes, and discards all
    /// subsequent non-delimiter bytes until the next `0x00` frame boundary so dropped interior
    /// bytes can never splice two partial frames together.
    pub fn note_hardware_rx_error(&mut self) {
        self.decoder.reset();
        self.poisoned_until_delimiter = true;
        self.crc_error_count = self.crc_error_count.saturating_add(1);
    }

    /// Feeds a received byte slice stamped with monotonic MCU receive time `rx_mcu_us`.
    pub fn ingest_rx_bytes(&mut self, rx_mcu_us: u64, bytes: &[u8]) -> TrunkRxStep {
        let mut step = TrunkRxStep::default();

        for &byte in bytes {
            if self.poisoned_until_delimiter {
                if byte == 0x00 {
                    self.poisoned_until_delimiter = false;
                }
                continue;
            }

            let Some(outcome) = self.decoder.push_byte(byte) else {
                continue;
            };

            match outcome {
                Ok(frame) => {
                    if let CompanionFrame::Command(cmd) = frame
                        && cmd.mcu_session_nonce != self.session_nonce
                    {
                        continue;
                    }
                    if let CompanionFrame::ArmRequest(req) = frame {
                        if req.mcu_session_nonce != self.session_nonce {
                            continue;
                        }
                        if self
                            .last_arm_seq
                            .is_some_and(|last_seq| !seq_is_newer(req.seq, last_seq))
                        {
                            self.replayed_arm_requests =
                                self.replayed_arm_requests.saturating_add(1);
                            step.replayed_arm_requests =
                                step.replayed_arm_requests.saturating_add(1);
                            continue;
                        }
                    }
                    if self.last_companion_rx_mcu_us.is_some_and(|prev_rx| {
                        rx_mcu_us.saturating_sub(prev_rx) > SESSION_SEQ_RESET_US
                    }) {
                        self.last_cmd_seq = None;
                        self.hello_pending = true;
                    }
                    self.last_companion_rx_mcu_us = Some(rx_mcu_us);

                    match frame {
                        CompanionFrame::Ping(PingFrame {
                            ping_seq,
                            t1_companion_tx_us,
                        }) => {
                            self.rx_frames_ok = self.rx_frames_ok.saturating_add(1);
                            step.valid_frames = step.valid_frames.saturating_add(1);
                            step.latest_transport_rx_mcu_us = Some(rx_mcu_us);
                            self.push_pending_pong(PendingPongSlot {
                                ping_seq,
                                t1_companion_tx_us,
                                t2_mcu_rx_us: rx_mcu_us,
                            });
                            step.pongs_queued = step.pongs_queued.saturating_add(1);
                        }
                        CompanionFrame::Command(cmd) => {
                            if self
                                .last_cmd_seq
                                .is_none_or(|last_seq| seq_is_newer(cmd.seq, last_seq))
                            {
                                self.last_cmd_seq = Some(cmd.seq);
                                self.rx_frames_ok = self.rx_frames_ok.saturating_add(1);
                                step.valid_frames = step.valid_frames.saturating_add(1);
                                step.latest_transport_rx_mcu_us = Some(rx_mcu_us);
                                step.latest_command = Some((rx_mcu_us, cmd));
                            } else {
                                self.replayed_commands = self.replayed_commands.saturating_add(1);
                                step.replayed_commands = step.replayed_commands.saturating_add(1);
                            }
                        }
                        CompanionFrame::Hello(hello) => {
                            self.rx_frames_ok = self.rx_frames_ok.saturating_add(1);
                            step.valid_frames = step.valid_frames.saturating_add(1);
                            step.latest_transport_rx_mcu_us = Some(rx_mcu_us);
                            if self
                                .peer_hello
                                .is_none_or(|prev| prev.session_nonce != hello.session_nonce)
                            {
                                self.last_cmd_seq = None;
                                self.clear_sent_pongs();
                                self.hello_pending = true;
                            }
                            self.peer_hello = Some(hello);
                            step.hellos_received = step.hellos_received.saturating_add(1);
                        }
                        CompanionFrame::ArmRequest(req) => {
                            self.last_arm_seq = Some(req.seq);
                            self.rx_frames_ok = self.rx_frames_ok.saturating_add(1);
                            step.valid_frames = step.valid_frames.saturating_add(1);
                            step.latest_transport_rx_mcu_us = Some(rx_mcu_us);
                            step.latest_arm_request = Some((rx_mcu_us, req));
                        }
                    }
                }
                Err(err) => {
                    if err.is_protocol_mismatch() {
                        if matches!(err, DecodeError::WrongDirection { .. }) {
                            self.wrong_direction_count =
                                self.wrong_direction_count.saturating_add(1);
                        }
                        self.schema_mismatch_count = self.schema_mismatch_count.saturating_add(1);
                        step.schema_mismatches = step.schema_mismatches.saturating_add(1);
                    } else {
                        if matches!(err, DecodeError::FrameOverflow) {
                            self.rx_overflows = self.rx_overflows.saturating_add(1);
                        }
                        self.crc_error_count = self.crc_error_count.saturating_add(1);
                        step.decode_errors = step.decode_errors.saturating_add(1);
                    }
                }
            }
        }

        step
    }

    fn push_pending_pong(&mut self, slot: PendingPongSlot) {
        if self.pong_len < MAX_PONGS {
            let tail = (self.pong_head + self.pong_len) % MAX_PONGS;
            self.pending_pongs[tail] = Some(slot);
            self.pong_len += 1;
        } else {
            // Bounded ring full (e.g. prolonged CTS stall while Ping arrives): overwrite oldest
            // so the freshest Ping observation responds first once CTS clears.
            self.pending_pongs[self.pong_head] = Some(slot);
            self.pong_head = (self.pong_head + 1) % MAX_PONGS;
        }
    }

    fn pop_pending_pong(&mut self) -> Option<PendingPongSlot> {
        if self.pong_len == 0 {
            return None;
        }
        let slot = self.pending_pongs[self.pong_head].take();
        self.pong_head = (self.pong_head + 1) % MAX_PONGS;
        self.pong_len -= 1;
        slot
    }

    /// Pops the oldest queued `Ping` observation (if any) and encodes a COBS-delimited `Pong`
    /// stamped with `t3_mcu_tx_us = tx_mcu_us.max(t2_mcu_rx_us)` into `out`.
    pub fn encode_next_pong<'a>(
        &mut self,
        tx_mcu_us: u64,
        out: &'a mut [u8],
    ) -> Result<Option<&'a [u8]>, EncodeError> {
        let Some(slot) = self.pending_pongs[self.pong_head] else {
            return Ok(None);
        };
        let t3_mcu_tx_us = tx_mcu_us.max(slot.t2_mcu_rx_us);
        let frame = McuFrame::Pong(PongFrame {
            ping_seq: slot.ping_seq,
            t1_companion_tx_us: slot.t1_companion_tx_us,
            t2_mcu_rx_us: slot.t2_mcu_rx_us,
            t3_mcu_tx_us,
        });
        let wire = encode_mcu_frame(&frame, out)?;
        let _ = self.pop_pending_pong();
        self.record_sent_pong(slot.ping_seq, t3_mcu_tx_us);
        Ok(Some(wire))
    }

    /// Encodes an MCU [`HelloFrame`] advertising [`Self::session_nonce`], [`Self::last_arm_seq`],
    /// [`crate::WIRE_PROTOCOL_VERSION`], [`crate::WIRE_SCHEMA_HASH`], and [`crate::WIRE_BUILD_ID`]
    /// into `out`.
    pub fn encode_hello<'a>(
        &mut self,
        tx_mcu_us: u64,
        out: &'a mut [u8],
    ) -> Result<&'a [u8], EncodeError> {
        let frame = McuFrame::Hello(HelloFrame::current_with_arm_seq(
            self.session_nonce,
            self.last_arm_seq,
        ));
        let wire = encode_mcu_frame(&frame, out)?;
        self.hello_pending = false;
        self.last_hello_tx_mcu_us = Some(tx_mcu_us);
        if self.param_snapshot.is_some() {
            self.param_snapshot_pending = true;
        }
        Ok(wire)
    }

    /// Encodes the configured [`ParamSnapshot`] stamped once with [`Self::session_nonce`] into
    /// `out`, clearing the pending send flag on completion (or on invalid-payload serialization
    /// failure so an unencodable snapshot cannot wedge telemetry).
    pub fn encode_param_snapshot<'a>(
        &mut self,
        out: &'a mut [u8],
    ) -> Result<Option<&'a [u8]>, EncodeError> {
        let Some(mut snap) = self.param_snapshot else {
            self.param_snapshot_pending = false;
            return Ok(None);
        };
        snap.session_nonce = self.session_nonce;
        match encode_mcu_frame(&McuFrame::ParamSnapshot(snap), out) {
            Ok(wire) => {
                self.param_snapshot_pending = false;
                Ok(Some(wire))
            }
            Err(err) => {
                if matches!(err, EncodeError::SerializeFailure) {
                    self.param_snapshot_pending = false;
                }
                Err(err)
            }
        }
    }

    /// Encodes an [`McuTelemetry`] frame into `out`, merging the latest cumulative
    /// [`Self::crc_error_count`] and [`Self::schema_mismatch_count`].
    pub fn encode_telemetry<'a>(
        &mut self,
        mut telemetry: McuTelemetry,
        out: &'a mut [u8],
    ) -> Result<&'a [u8], EncodeError> {
        telemetry.crc_error_count = telemetry.crc_error_count.max(self.crc_error_count);
        telemetry.schema_mismatch_count = telemetry
            .schema_mismatch_count
            .max(self.schema_mismatch_count);
        encode_mcu_frame(&McuFrame::Telemetry(telemetry), out)
    }

    /// Encodes a `200 Hz` [`JointTelemetry`] frame into `out`.
    pub fn encode_joint_telemetry<'a>(
        &mut self,
        telemetry: JointTelemetry,
        out: &'a mut [u8],
    ) -> Result<&'a [u8], EncodeError> {
        encode_mcu_frame(&McuFrame::JointTelemetry(telemetry), out)
    }

    /// Encodes the next highest-priority outbound frame (`Pong` > due `Hello` > pending
    /// `ParamSnapshot` > `Telemetry`) into `out`, returning `(encoded_slice, consumed_telemetry)`.
    pub fn encode_next_outbound<'a>(
        &mut self,
        tx_mcu_us: u64,
        pending_telemetry: Option<McuTelemetry>,
        out: &'a mut [u8],
    ) -> Result<(Option<&'a [u8]>, bool), EncodeError> {
        if self.has_pending_pong() {
            let wire = self.encode_next_pong(tx_mcu_us, out)?;
            return Ok((wire, false));
        }
        if self.is_hello_due(tx_mcu_us) {
            let wire = self.encode_hello(tx_mcu_us, out)?;
            return Ok((Some(wire), false));
        }
        if self.has_pending_param_snapshot() {
            let wire = self.encode_param_snapshot(out)?;
            return Ok((wire, false));
        }
        if let Some(telem) = pending_telemetry {
            let wire = self.encode_telemetry(telem, out)?;
            return Ok((Some(wire), true));
        }
        Ok((None, false))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame::{
        MAX_WIRE_FRAME_LEN, decode_mcu_frame, encode_companion_frame,
        encode_raw_payload_with_header,
    };
    use crate::{
        CompanionMode, ControlAuthority, ImuTelemetry, ParamLoadStatus, VehicleDomain,
        WIRE_BUILD_ID, WIRE_PROTOCOL_VERSION, WIRE_SCHEMA_HASH, WireDirection,
    };

    fn sample_telemetry(
        uptime_us: u64,
        crc_error_count: u32,
        schema_mismatch_count: u32,
    ) -> McuTelemetry {
        McuTelemetry {
            uptime_us,
            domain: Some(VehicleDomain::Quadcopter),
            param_status: ParamLoadStatus::Loaded,
            active_authority: ControlAuthority::McuFailsafe,
            armed: false,
            arm_blockers: 0,
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            imu: ImuTelemetry::Sample {
                sample_mcu_us: uptime_us,
                latest_read_ok: true,
                body_rates_rad_s: [0.01, -0.02, 0.03],
                accel_body_m_s2: [0.0, 0.0, -9.806_65],
                temp_c: 26.0,
            },
            imu_fault_count: 0,
            loop_dt_us: 1_000,
            max_loop_dt_us: 1_050,
            failsafe_count: 0,
            crc_error_count,
            schema_mismatch_count,
        }
    }

    // spec: wire-link / Pure `#![no_std]` MCU wire trunk endpoint state machine
    #[test]
    fn trunk_baud_validator_enforces_exact_inclusive_bounds() {
        assert!(!is_valid_trunk_baud(0));
        assert!(!is_valid_trunk_baud(115_200));
        assert!(!is_valid_trunk_baud(MIN_TRUNK_BAUD - 1));
        assert!(is_valid_trunk_baud(MIN_TRUNK_BAUD));
        assert!(is_valid_trunk_baud(DEFAULT_TRUNK_BAUD));
        assert!(is_valid_trunk_baud(1_000_000));
        assert!(is_valid_trunk_baud(2_000_000));
        assert!(is_valid_trunk_baud(MAX_TRUNK_BAUD));
        assert!(!is_valid_trunk_baud(MAX_TRUNK_BAUD + 1));
        assert!(!is_valid_trunk_baud(u32::MAX));
    }

    // spec: wire-link / Pure `#![no_std]` MCU wire trunk endpoint state machine
    #[test]
    fn hardware_rx_error_poisons_spliced_half_frames_and_prioritizes_pong_hello_telemetry() {
        let mut ep = McuTrunkEndpoint::<4>::default();
        assert_eq!(ep.session_nonce(), 1);
        assert_eq!(ep.peer_hello(), None);
        assert_eq!(ep.rx_frames_ok(), 0);
        assert_eq!(ep.crc_error_count(), 0);
        assert_eq!(ep.schema_mismatch_count(), 0);
        assert_eq!(ep.wrong_direction_count(), 0);
        assert_eq!(ep.rx_overflows(), 0);
        assert_eq!(ep.replayed_commands(), 0);
        assert_eq!(ep.pending_pong_count(), 0);
        assert!(!ep.has_pending_pong());
        assert!(ep.has_pending_hello());
        assert!(ep.is_hello_due(0));

        let cmd_a = CompanionCommand {
            seq: 11,
            mcu_session_nonce: 1,
            producer_mcu_us: 500_000,
            source_age_us: 0,
            mode: CompanionMode::AutonomousVelocity {
                vx_m_s: 1.5,
                vy_m_s: -0.25,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.2,
            },
        };
        let cmd_b = CompanionCommand {
            seq: 12,
            mcu_session_nonce: 1,
            producer_mcu_us: 520_000,
            source_age_us: 0,
            mode: CompanionMode::TeleopVelocity {
                vx_m_s: 0.75,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: -0.1,
            },
        };
        let ping = PingFrame {
            ping_seq: 42,
            t1_companion_tx_us: 100_000,
        };

        let mut buf_a = [0u8; MAX_WIRE_FRAME_LEN];
        let mut buf_b = [0u8; MAX_WIRE_FRAME_LEN];
        let mut buf_p = [0u8; MAX_WIRE_FRAME_LEN];
        let wire_a = encode_companion_frame(&CompanionFrame::Command(cmd_a), &mut buf_a).unwrap();
        let wire_b = encode_companion_frame(&CompanionFrame::Command(cmd_b), &mut buf_b).unwrap();
        let wire_p = encode_companion_frame(&CompanionFrame::Ping(ping), &mut buf_p).unwrap();

        // 1. Feed first half of wire_a, then inject UART Overrun before 0x00, then feed complete wire_p.
        let split = wire_a.len() / 2;
        assert_eq!(
            ep.ingest_rx_bytes(600_100, &wire_a[..split]),
            TrunkRxStep::default()
        );
        ep.note_hardware_rx_error();
        assert_eq!(ep.crc_error_count(), 1);
        assert_eq!(ep.schema_mismatch_count(), 0);

        let poisoned_tail = ep.ingest_rx_bytes(600_150, wire_p);
        assert_eq!(poisoned_tail, TrunkRxStep::default());
        assert_eq!(ep.crc_error_count(), 1);
        assert_eq!(ep.rx_frames_ok(), 0);
        assert!(!ep.has_pending_pong());

        // 2. Fragmented wire_p + CRC-corrupted frame + wire_b after poison clears on wire_p's 0x00.
        let mut corrupted = [0u8; MAX_WIRE_FRAME_LEN];
        corrupted[..wire_a.len()].copy_from_slice(wire_a);
        corrupted[2] ^= 0x01;
        if corrupted[2] == 0x00 {
            corrupted[2] = 0x7F;
        }

        for (idx, chunk) in wire_p.chunks(3).enumerate() {
            let rx_t = 610_000 + (idx as u64) * 10;
            let step = ep.ingest_rx_bytes(rx_t, chunk);
            if idx + 1 < wire_p.chunks(3).len() {
                assert_eq!(step.valid_frames, 0);
            } else {
                assert_eq!(step.valid_frames, 1);
                assert_eq!(step.pongs_queued, 1);
                assert_eq!(step.latest_transport_rx_mcu_us, Some(rx_t));
            }
        }
        let expected_t2 = 610_000 + ((wire_p.chunks(3).len() - 1) as u64) * 10;

        let bad_step = ep.ingest_rx_bytes(615_000, &corrupted[..wire_a.len()]);
        assert_eq!(bad_step.decode_errors, 1);
        assert_eq!(bad_step.schema_mismatches, 0);
        assert_eq!(bad_step.latest_transport_rx_mcu_us, None);
        assert_eq!(ep.crc_error_count(), 2);
        assert_eq!(ep.schema_mismatch_count(), 0);

        let good_step = ep.ingest_rx_bytes(620_000, wire_b);
        assert_eq!(good_step.valid_frames, 1);
        assert_eq!(good_step.latest_command, Some((620_000, cmd_b)));
        assert_eq!(good_step.latest_transport_rx_mcu_us, Some(620_000));
        assert_eq!(ep.rx_frames_ok(), 2);

        // 3. Outbound priority: Pong #1 -> startup Hello #2 -> McuTelemetry #3 -> None -> 1 Hz Hello #4.
        let telem = sample_telemetry(620_500, 0, 0);
        let mut out = [0u8; MAX_WIRE_FRAME_LEN];

        let (first_wire, used_telem_1) = ep
            .encode_next_outbound(620_550, Some(telem), &mut out)
            .expect("encode pong first");
        assert!(!used_telem_1);
        assert_eq!(
            decode_mcu_frame(first_wire.expect("pong bytes")).expect("decode pong"),
            McuFrame::Pong(PongFrame {
                ping_seq: 42,
                t1_companion_tx_us: 100_000,
                t2_mcu_rx_us: expected_t2,
                t3_mcu_tx_us: 620_550,
            })
        );
        assert!(!ep.has_pending_pong());
        assert!(ep.has_pending_hello());

        // Tiny output buffer for Hello must NOT clear `hello_pending`.
        let mut tiny = [0u8; 4];
        assert_eq!(
            ep.encode_next_outbound(620_575, Some(telem), &mut tiny),
            Err(EncodeError::OutputBufferTooSmall)
        );
        assert!(ep.has_pending_hello());

        let (hello_wire, used_telem_hello) = ep
            .encode_next_outbound(620_575, Some(telem), &mut out)
            .expect("encode startup hello second");
        assert!(!used_telem_hello);
        assert!(!ep.has_pending_hello());
        assert_eq!(
            decode_mcu_frame(hello_wire.expect("hello bytes")).expect("decode hello"),
            McuFrame::Hello(HelloFrame {
                wire_version: WIRE_PROTOCOL_VERSION,
                schema_hash: WIRE_SCHEMA_HASH,
                build_id: WIRE_BUILD_ID,
                session_nonce: 1,
                last_arm_seq: None,
            })
        );

        let (telem_wire, used_telem_2) = ep
            .encode_next_outbound(620_600, Some(telem), &mut out)
            .expect("encode telemetry third");
        assert!(used_telem_2);
        match decode_mcu_frame(telem_wire.expect("telem bytes")).expect("decode telem") {
            McuFrame::Telemetry(t) => {
                assert_eq!(t.crc_error_count, 2);
                assert_eq!(t.schema_mismatch_count, 0);
                assert_eq!(t.uptime_us, 620_500);
            }
            other => panic!("expected Telemetry, got {other:?}"),
        }

        // Just before 1 Hz boundary (620_575 + 999_999 = 1_620_574): no Hello due!
        assert!(!ep.is_hello_due(1_620_574));
        assert_eq!(
            ep.encode_next_outbound(1_620_574, None, &mut out),
            Ok((None, false))
        );

        // Exact 1 Hz boundary (620_575 + 1_000_000 = 1_620_575): periodic 1 Hz Hello emits!
        assert!(ep.is_hello_due(1_620_575));
        let (periodic_hello, used_telem_3) = ep
            .encode_next_outbound(1_620_575, None, &mut out)
            .expect("periodic 1Hz hello");
        assert!(!used_telem_3);
        assert!(matches!(
            decode_mcu_frame(periodic_hello.expect("periodic hello")),
            Ok(McuFrame::Hello(_))
        ));
    }

    // spec: wire-link / Pure `#![no_std]` MCU wire trunk endpoint state machine
    #[test]
    fn echoed_mcu_frames_and_schema_skew_never_refresh_heartbeat_or_inflate_crc_errors() {
        let mut ep = McuTrunkEndpoint::<2>::with_session_nonce(0);
        assert_eq!(ep.session_nonce(), 1);

        let mut out = [0u8; MAX_WIRE_FRAME_LEN];
        let hello_echo_len = ep.encode_hello(10_000, &mut out).unwrap().len();
        let mut hello_echo = [0u8; MAX_WIRE_FRAME_LEN];
        hello_echo[..hello_echo_len].copy_from_slice(&out[..hello_echo_len]);

        let telem_echo_len = ep
            .encode_telemetry(sample_telemetry(14_000, 0, 0), &mut out)
            .unwrap()
            .len();
        let mut telem_echo = [0u8; MAX_WIRE_FRAME_LEN];
        telem_echo[..telem_echo_len].copy_from_slice(&out[..telem_echo_len]);

        // Queue and encode a real Pong so we can feed its exact wire bytes back as a UART loopback echo.
        let mut ping_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let ping_wire = encode_companion_frame(
            &CompanionFrame::Ping(PingFrame {
                ping_seq: 1,
                t1_companion_tx_us: 15_000,
            }),
            &mut ping_buf,
        )
        .unwrap();
        let ping_step = ep.ingest_rx_bytes(15_100, ping_wire);
        assert_eq!(ping_step.latest_transport_rx_mcu_us, Some(15_100));

        let pong_echo_len = ep
            .encode_next_pong(15_120, &mut out)
            .unwrap()
            .unwrap()
            .len();
        let mut pong_echo = [0u8; MAX_WIRE_FRAME_LEN];
        pong_echo[..pong_echo_len].copy_from_slice(&out[..pong_echo_len]);

        // Feed echoed MCU Hello, Telemetry, and Pong back into MCU RX:
        // None of them may refresh `latest_transport_rx_mcu_us` or increment `crc_error_count`!
        for (idx, echoed) in [
            &hello_echo[..hello_echo_len],
            &telem_echo[..telem_echo_len],
            &pong_echo[..pong_echo_len],
        ]
        .into_iter()
        .enumerate()
        {
            let step = ep.ingest_rx_bytes(50_000 + (idx as u64) * 4_000, echoed);
            assert_eq!(step.latest_transport_rx_mcu_us, None);
            assert_eq!(step.valid_frames, 0);
            assert_eq!(step.decode_errors, 0);
            assert_eq!(step.schema_mismatches, 1);
        }
        assert_eq!(ep.crc_error_count(), 0);
        assert_eq!(ep.wrong_direction_count(), 3);
        assert_eq!(ep.schema_mismatch_count(), 3);

        // Feed CRC-valid UnsupportedVersion and SchemaMismatch frames from a skewed companion build:
        let mut ver_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let bad_ver = encode_raw_payload_with_header(
            WIRE_PROTOCOL_VERSION + 1,
            WireDirection::CompanionToMcu.as_byte(),
            WIRE_SCHEMA_HASH,
            &[0x7F, 0xAA],
            &mut ver_buf,
        )
        .unwrap();
        let ver_step = ep.ingest_rx_bytes(70_000, bad_ver);
        assert_eq!(ver_step.latest_transport_rx_mcu_us, None);
        assert_eq!(ver_step.decode_errors, 0);
        assert_eq!(ver_step.schema_mismatches, 1);

        let mut schema_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let bad_schema = encode_raw_payload_with_header(
            WIRE_PROTOCOL_VERSION,
            WireDirection::CompanionToMcu.as_byte(),
            WIRE_SCHEMA_HASH ^ 0xDEAD_BEEF,
            &[0x7F, 0xBB],
            &mut schema_buf,
        )
        .unwrap();
        let schema_step = ep.ingest_rx_bytes(75_000, bad_schema);
        assert_eq!(schema_step.latest_transport_rx_mcu_us, None);
        assert_eq!(schema_step.decode_errors, 0);
        assert_eq!(schema_step.schema_mismatches, 1);

        assert_eq!(ep.crc_error_count(), 0);
        assert_eq!(ep.wrong_direction_count(), 3);
        assert_eq!(ep.schema_mismatch_count(), 5);

        // Merged telemetry preserves separate `crc_error_count` vs `schema_mismatch_count` (and external max).
        let merged_wire = ep
            .encode_telemetry(sample_telemetry(80_000, 7, 2), &mut out)
            .unwrap();
        match decode_mcu_frame(merged_wire).unwrap() {
            McuFrame::Telemetry(t) => {
                assert_eq!(t.crc_error_count, 7);
                assert_eq!(t.schema_mismatch_count, 5);
            }
            other => panic!("expected Telemetry, got {other:?}"),
        }

        let ext_schema_wire = ep
            .encode_telemetry(sample_telemetry(84_000, 0, 9), &mut out)
            .unwrap();
        match decode_mcu_frame(ext_schema_wire).unwrap() {
            McuFrame::Telemetry(t) => {
                assert_eq!(t.crc_error_count, 0);
                assert_eq!(t.schema_mismatch_count, 9);
            }
            other => panic!("expected Telemetry, got {other:?}"),
        }
    }

    // spec: wire-link / Pure `#![no_std]` MCU wire trunk endpoint state machine
    #[test]
    fn pong_ring_saturation_command_seq_replay_and_session_reset_boundaries() {
        let mut ep = McuTrunkEndpoint::<2>::with_session_nonce(u32::MAX);
        assert_eq!(ep.session_nonce(), u32::MAX);
        let mut out = [0u8; MAX_WIRE_FRAME_LEN];
        let _ = ep.encode_hello(1_000, &mut out).unwrap();

        // 1. Enqueue 3 Pings into capacity-2 ring: seq 1 evicted, leaving seq 2 then seq 3.
        for seq in 1..=3u32 {
            let mut pbuf = [0u8; MAX_WIRE_FRAME_LEN];
            let wire = encode_companion_frame(
                &CompanionFrame::Ping(PingFrame {
                    ping_seq: seq,
                    t1_companion_tx_us: u64::from(seq) * 1_000,
                }),
                &mut pbuf,
            )
            .unwrap();
            let step = ep.ingest_rx_bytes(u64::from(seq) * 10_000, wire);
            assert_eq!(step.pongs_queued, 1);
        }
        assert_eq!(ep.pending_pong_count(), 2);

        let mut tiny = [0u8; 4];
        assert_eq!(
            ep.encode_next_pong(25_000, &mut tiny),
            Err(EncodeError::OutputBufferTooSmall)
        );
        assert_eq!(ep.pending_pong_count(), 2);

        let p2_wire = ep.encode_next_pong(19_500, &mut out).unwrap().unwrap();
        assert_eq!(
            decode_mcu_frame(p2_wire).unwrap(),
            McuFrame::Pong(PongFrame {
                ping_seq: 2,
                t1_companion_tx_us: 2_000,
                t2_mcu_rx_us: 20_000,
                t3_mcu_tx_us: 20_000,
            })
        );
        let p3_wire = ep.encode_next_pong(30_045, &mut out).unwrap().unwrap();
        assert_eq!(
            decode_mcu_frame(p3_wire).unwrap(),
            McuFrame::Pong(PongFrame {
                ping_seq: 3,
                t1_companion_tx_us: 3_000,
                t2_mcu_rx_us: 30_000,
                t3_mcu_tx_us: 30_045,
            })
        );
        assert_eq!(ep.encode_next_pong(31_000, &mut out), Ok(None));

        // 2. Oversized burst (> 255 COBS body bytes) increments both `rx_overflows` and `crc_error_count`.
        let burst = [0x42u8; MAX_WIRE_FRAME_LEN];
        assert_eq!(ep.ingest_rx_bytes(40_000, &burst), TrunkRxStep::default());
        let delim_step = ep.ingest_rx_bytes(40_010, &[0x00]);
        assert_eq!(delim_step.decode_errors, 1);
        assert_eq!(ep.rx_overflows(), 1);
        assert_eq!(ep.crc_error_count(), 1);

        // 3. Companion Hello + strictly advancing `CompanionCommand.seq` + replay rejection + nonce/timeout reset.
        let mut cbuf = [0u8; MAX_WIRE_FRAME_LEN];
        let hello_100 = HelloFrame {
            wire_version: WIRE_PROTOCOL_VERSION,
            schema_hash: WIRE_SCHEMA_HASH,
            build_id: 0x1234_5678_9ABC_DEF0,
            session_nonce: 100,
            last_arm_seq: None,
        };
        let h1_step = ep.ingest_rx_bytes(
            50_000,
            encode_companion_frame(&CompanionFrame::Hello(hello_100), &mut cbuf).unwrap(),
        );
        assert_eq!(h1_step.hellos_received, 1);
        assert_eq!(h1_step.latest_transport_rx_mcu_us, Some(50_000));
        assert_eq!(ep.peer_hello(), Some(hello_100));
        assert!(ep.has_pending_hello());
        let _ = ep.encode_hello(50_100, &mut out).unwrap();
        assert!(!ep.has_pending_hello());

        let mk_cmd = |seq: u32, mode: CompanionMode| CompanionCommand {
            seq,
            mcu_session_nonce: u32::MAX,
            producer_mcu_us: 60_000,
            source_age_us: 0,
            mode,
        };
        let s_cmd10 = ep.ingest_rx_bytes(
            60_000,
            encode_companion_frame(
                &CompanionFrame::Command(mk_cmd(10, CompanionMode::HoldPosition)),
                &mut cbuf,
            )
            .unwrap(),
        );
        assert_eq!(
            s_cmd10.latest_command,
            Some((60_000, mk_cmd(10, CompanionMode::HoldPosition)))
        );

        // Same-session Hello (nonce == 100) must NOT reset `last_cmd_seq` or queue a duplicate reply Hello!
        let _ = ep.ingest_rx_bytes(
            70_000,
            encode_companion_frame(&CompanionFrame::Hello(hello_100), &mut cbuf).unwrap(),
        );
        assert!(!ep.has_pending_hello());

        // Replayed seq 10 and older seq 1 across continuous <= 200_000 us intervals (`280_000 - 80_000 == 200_000`,
        // then `320_000 - 280_000 == 40_000`, `260 ms` past the last accepted command!) are rejected and
        // NEVER refresh `latest_transport_rx_mcu_us` or increment `valid_frames`!
        let ok_before_replays = ep.rx_frames_ok();
        for (rx_t, stale_seq) in [(80_000u64, 10u32), (280_000u64, 1u32), (320_000u64, 10u32)] {
            let stale_step = ep.ingest_rx_bytes(
                rx_t,
                encode_companion_frame(
                    &CompanionFrame::Command(mk_cmd(stale_seq, CompanionMode::Disarmed)),
                    &mut cbuf,
                )
                .unwrap(),
            );
            assert_eq!(stale_step.latest_command, None);
            assert_eq!(stale_step.valid_frames, 0);
            assert_eq!(stale_step.replayed_commands, 1);
            assert_eq!(stale_step.latest_transport_rx_mcu_us, None);
        }
        assert_eq!(ep.rx_frames_ok(), ok_before_replays);
        assert_eq!(ep.replayed_commands(), 3);

        // Fast companion restart (< 200 ms) sending a new `session_nonce == 101` resets `last_cmd_seq` so seq 1 is accepted!
        let hello_101 = HelloFrame {
            session_nonce: 101,
            ..hello_100
        };
        let _ = ep.ingest_rx_bytes(
            330_000,
            encode_companion_frame(&CompanionFrame::Hello(hello_101), &mut cbuf).unwrap(),
        );
        assert!(ep.has_pending_hello());
        let after_nonce_step = ep.ingest_rx_bytes(
            331_000,
            encode_companion_frame(
                &CompanionFrame::Command(mk_cmd(1, CompanionMode::HoldPosition)),
                &mut cbuf,
            )
            .unwrap(),
        );
        assert_eq!(
            after_nonce_step.latest_command,
            Some((331_000, mk_cmd(1, CompanionMode::HoldPosition)))
        );

        // Advance to seq 50 at 340_000, then stay silent for `200_001 us` (`540_001 - 340_000 > 200_000`):
        // silence timeout resets `last_cmd_seq` so seq 1 is accepted even before Hello arrives!
        let _ = ep.ingest_rx_bytes(
            340_000,
            encode_companion_frame(
                &CompanionFrame::Command(mk_cmd(50, CompanionMode::HoldPosition)),
                &mut cbuf,
            )
            .unwrap(),
        );
        let after_silence_step = ep.ingest_rx_bytes(
            540_001,
            encode_companion_frame(
                &CompanionFrame::Command(mk_cmd(1, CompanionMode::Disarmed)),
                &mut cbuf,
            )
            .unwrap(),
        );
        assert_eq!(
            after_silence_step.latest_command,
            Some((540_001, mk_cmd(1, CompanionMode::Disarmed)))
        );

        // `reset()` wraps `u32::MAX + 1 -> 0 -> 1` cleanly and resets all state.
        ep.reset();
        assert_eq!(ep.session_nonce(), 1);
        assert_eq!(ep.peer_hello(), None);
        assert_eq!(ep.rx_frames_ok(), 0);
        assert_eq!(ep.crc_error_count(), 0);
        assert_eq!(ep.schema_mismatch_count(), 0);
        assert_eq!(ep.wrong_direction_count(), 0);
        assert_eq!(ep.rx_overflows(), 0);
        assert_eq!(ep.replayed_commands(), 0);
        assert!(ep.has_pending_hello());
    }

    // spec: wire-link / Pure `#![no_std]` MCU wire trunk endpoint state machine
    #[test]
    fn boot_session_nonce_derivation_and_reseed_avalanche_and_zero_guard() {
        const fn mod_inv_u32(c: u32) -> u32 {
            let mut x = c;
            x = x.wrapping_mul(2u32.wrapping_sub(c.wrapping_mul(x)));
            x = x.wrapping_mul(2u32.wrapping_sub(c.wrapping_mul(x)));
            x = x.wrapping_mul(2u32.wrapping_sub(c.wrapping_mul(x)));
            x.wrapping_mul(2u32.wrapping_sub(c.wrapping_mul(x)))
        }

        const fn inv_fmix32(mut h: u32) -> u32 {
            h ^= h >> 16;
            h = h.wrapping_mul(mod_inv_u32(0xC2B2_AE35));
            h ^= h >> 13;
            h ^= h >> 26;
            h = h.wrapping_mul(mod_inv_u32(0x85EB_CA6B));
            h ^= h >> 16;
            h
        }

        fn oracle_fmix(mut x: u32) -> u32 {
            x ^= x >> 16;
            x = (u64::from(x) * 0x85EB_CA6B) as u32;
            x ^= x >> 13;
            x = (u64::from(x) * 0xC2B2_AE35) as u32;
            x ^= x >> 16;
            x
        }

        fn oracle_boot_nonce(words: &[u32]) -> u32 {
            let mut acc = WIRE_SCHEMA_HASH ^ 0x9E37_79B9;
            for &w in words {
                acc = oracle_fmix(acc ^ w);
            }
            let out = oracle_fmix(acc ^ (words.len() as u32));
            if out == 0 { 1 } else { out }
        }

        let cases: [&[u32]; 4] = [
            &[],
            &[0x0000_0001],
            &[0x1234_5678, 0x9ABC_DEF0, 0xCAFE_BABE, 0xDEAD_BEEF],
            &[0x1234_5678, 0x9ABC_DEF1, 0xCAFE_BABE, 0xDEAD_BEEF],
        ];
        for words in cases {
            let actual = derive_boot_session_nonce(words);
            assert_eq!(actual, oracle_boot_nonce(words));
            assert_ne!(actual, 0);
        }
        assert_ne!(
            derive_boot_session_nonce(cases[2]),
            derive_boot_session_nonce(cases[3])
        );

        // Exact algebraic preimage of `out == 0` (`fmix32(acc_1 ^ 1) == 0` <=> `acc_1 == 1`)
        // exercises the `0 -> 1` non-zero session nonce guard regardless of `WIRE_SCHEMA_HASH`!
        let zero_preimage = (WIRE_SCHEMA_HASH ^ 0x9E37_79B9) ^ inv_fmix32(1);
        assert_eq!(derive_boot_session_nonce(&[zero_preimage]), 1);

        // Verify `reseed_session_nonce` updates `session_nonce` (clamping `0 -> 1`), queues an
        // immediate `HelloFrame`, and clears `last_cmd_seq` so fresh boot commands starting at 1 accept.
        let mut ep = McuTrunkEndpoint::<2>::new();
        let mut out = [0u8; MAX_WIRE_FRAME_LEN];
        let mut cbuf = [0u8; MAX_WIRE_FRAME_LEN];
        let _ = ep.encode_hello(1_000, &mut out).unwrap();
        assert!(!ep.has_pending_hello());

        let cmd_50 = CompanionCommand {
            seq: 50,
            mcu_session_nonce: 1,
            producer_mcu_us: 2_000,
            source_age_us: 0,
            mode: CompanionMode::HoldPosition,
        };
        let _ = ep.ingest_rx_bytes(
            2_000,
            encode_companion_frame(&CompanionFrame::Command(cmd_50), &mut cbuf).unwrap(),
        );

        ep.reseed_session_nonce(0);
        assert_eq!(ep.session_nonce(), 1);
        assert!(ep.has_pending_hello());

        let _ = ep.encode_hello(3_000, &mut out).unwrap();
        assert!(!ep.has_pending_hello());

        let seeded = derive_boot_session_nonce(&[0xA5A5_0001, 0x5A5A_0002]);
        ep.reseed_session_nonce(seeded);
        assert_eq!(ep.session_nonce(), seeded);
        assert!(ep.has_pending_hello());

        let cmd_1 = CompanionCommand {
            seq: 1,
            mcu_session_nonce: seeded,
            producer_mcu_us: 4_000,
            source_age_us: 0,
            mode: CompanionMode::Disarmed,
        };
        let step_after_reseed = ep.ingest_rx_bytes(
            4_000,
            encode_companion_frame(&CompanionFrame::Command(cmd_1), &mut cbuf).unwrap(),
        );
        assert_eq!(step_after_reseed.latest_command, Some((4_000, cmd_1)));
        assert_eq!(step_after_reseed.latest_transport_rx_mcu_us, Some(4_000));
    }

    // spec: wire-link / Pure `#![no_std]` MCU wire trunk endpoint state machine
    #[test]
    fn bounded_boot_entropy_handles_never_ready_persistent_fault_and_stuck_sources() {
        struct ScriptedEntropySource<'a> {
            now_us: u64,
            step_per_poll_us: u64,
            osc_not_ready_checks: u32,
            script: &'a [BootEntropyPoll],
            cursor: usize,
            osc_started: bool,
            is_enabled: bool,
            fault_latched: bool,
            osc_start_calls: u32,
            osc_ready_checks: u32,
            enable_calls: u32,
            reset_calls: u32,
            poll_calls: u32,
            disable_calls: u32,
        }

        impl<'a> ScriptedEntropySource<'a> {
            fn new(now_us: u64, step_per_poll_us: u64, script: &'a [BootEntropyPoll]) -> Self {
                Self::with_osc_delay(now_us, step_per_poll_us, 0, script)
            }

            fn with_osc_delay(
                now_us: u64,
                step_per_poll_us: u64,
                osc_not_ready_checks: u32,
                script: &'a [BootEntropyPoll],
            ) -> Self {
                Self {
                    now_us,
                    step_per_poll_us,
                    osc_not_ready_checks,
                    script,
                    cursor: 0,
                    osc_started: false,
                    is_enabled: false,
                    fault_latched: false,
                    osc_start_calls: 0,
                    osc_ready_checks: 0,
                    enable_calls: 0,
                    reset_calls: 0,
                    poll_calls: 0,
                    disable_calls: 0,
                }
            }
        }

        impl BootEntropySource for ScriptedEntropySource<'_> {
            fn now_us(&mut self) -> u64 {
                self.now_us
            }

            fn start_oscillator(&mut self) {
                self.osc_started = true;
                self.osc_start_calls += 1;
            }

            fn is_oscillator_ready(&mut self) -> bool {
                assert!(
                    self.osc_started,
                    "oscillator check requires start_oscillator"
                );
                self.osc_ready_checks += 1;
                if self.osc_ready_checks <= self.osc_not_ready_checks {
                    self.now_us = self.now_us.saturating_add(self.step_per_poll_us);
                    return false;
                }
                true
            }

            fn enable(&mut self) {
                assert!(self.osc_started, "enable requires started oscillator");
                self.is_enabled = true;
                self.fault_latched = false;
                self.enable_calls += 1;
            }

            fn reset(&mut self) {
                assert!(self.is_enabled, "reset requires enabled peripheral");
                self.fault_latched = false;
                self.reset_calls += 1;
            }

            fn poll_word(&mut self) -> BootEntropyPoll {
                assert!(self.is_enabled, "poll_word requires enabled peripheral");
                self.poll_calls += 1;
                self.now_us = self.now_us.saturating_add(self.step_per_poll_us);
                if self.fault_latched {
                    return BootEntropyPoll::HardwareFault;
                }
                let ev = self
                    .script
                    .get(self.cursor)
                    .copied()
                    .unwrap_or(BootEntropyPoll::NotReady);
                self.cursor += 1;
                if matches!(ev, BootEntropyPoll::HardwareFault) {
                    self.fault_latched = true;
                }
                ev
            }

            fn disable(&mut self) {
                self.is_enabled = false;
                self.osc_started = false;
                self.disable_calls += 1;
            }
        }

        // 1. Healthy conditioning after bounded oscillator spin-up (`2` not-ready checks, then ready):
        //    discards initial seed word (`0xAAAA_0001`), returns `[0xBBBB_0002, 0xCCCC_0003]`, and
        //    gates both peripheral and oscillator off.
        let ok_script = [
            BootEntropyPoll::NotReady,
            BootEntropyPoll::Ready(0xAAAA_0001),
            BootEntropyPoll::Ready(0xBBBB_0002),
            BootEntropyPoll::Ready(0xCCCC_0003),
        ];
        let mut ok_src = ScriptedEntropySource::with_osc_delay(10_000, 200, 2, &ok_script);
        assert_eq!(
            collect_bounded_boot_entropy(
                &mut ok_src,
                BOOT_ENTROPY_DEADLINE_US,
                BOOT_ENTROPY_MAX_POLLS
            ),
            Ok([0xBBBB_0002, 0xCCCC_0003])
        );
        assert_eq!(ok_src.osc_start_calls, 1);
        assert_eq!(ok_src.osc_ready_checks, 3);
        assert_eq!(ok_src.enable_calls, 1);
        assert_eq!(ok_src.poll_calls, 4);
        assert_eq!(ok_src.disable_calls, 1);
        assert!(!ok_src.is_enabled);
        assert!(!ok_src.osc_started);
        assert_eq!(ok_src.reset_calls, 0);

        // 1b. Exact completion-time deadline boundary (matching reviewer's 3-poll schedule):
        //     polls complete at `+1_000 us`, `+1_999 us`, and `+2_000 us` (`Ok`) vs `+2_001 us`
        //     (`Err(DeadlineExceeded)`), and oscillator readiness completing at `+2_001 us` also
        //     aborts before `enable()` is ever called!
        struct CompletionScheduleSource<'a> {
            now_us: u64,
            osc_ready_at_us: Option<u64>,
            poll_complete_us: &'a [u64],
            words: &'a [u32],
            idx: usize,
            osc_started: bool,
            enabled: bool,
            disabled: bool,
        }

        impl BootEntropySource for CompletionScheduleSource<'_> {
            fn now_us(&mut self) -> u64 {
                self.now_us
            }

            fn start_oscillator(&mut self) {
                self.osc_started = true;
            }

            fn is_oscillator_ready(&mut self) -> bool {
                match self.osc_ready_at_us {
                    Some(ready_us) => {
                        self.now_us = ready_us;
                        true
                    }
                    None => {
                        self.now_us = self.now_us.saturating_add(500);
                        false
                    }
                }
            }

            fn enable(&mut self) {
                self.enabled = true;
            }

            fn reset(&mut self) {}

            fn poll_word(&mut self) -> BootEntropyPoll {
                self.now_us = self.poll_complete_us[self.idx];
                let w = self.words[self.idx];
                self.idx += 1;
                BootEntropyPoll::Ready(w)
            }

            fn disable(&mut self) {
                self.enabled = false;
                self.osc_started = false;
                self.disabled = true;
            }
        }

        let mut at_deadline = CompletionScheduleSource {
            now_us: 10_000,
            osc_ready_at_us: Some(10_000),
            poll_complete_us: &[11_000, 11_999, 12_000],
            words: &[1, 2, 3],
            idx: 0,
            osc_started: false,
            enabled: false,
            disabled: false,
        };
        assert_eq!(
            collect_bounded_boot_entropy(&mut at_deadline, 2_000, BOOT_ENTROPY_MAX_POLLS),
            Ok([2, 3])
        );
        assert!(at_deadline.disabled);

        let mut past_deadline_on_final_poll = CompletionScheduleSource {
            now_us: 10_000,
            osc_ready_at_us: Some(10_000),
            poll_complete_us: &[11_000, 11_999, 12_001],
            words: &[1, 2, 3],
            idx: 0,
            osc_started: false,
            enabled: false,
            disabled: false,
        };
        assert_eq!(
            collect_bounded_boot_entropy(
                &mut past_deadline_on_final_poll,
                2_000,
                BOOT_ENTROPY_MAX_POLLS
            ),
            Err(BootEntropyError::DeadlineExceeded)
        );
        assert_eq!(past_deadline_on_final_poll.idx, 3);
        assert!(past_deadline_on_final_poll.disabled);
        assert!(!past_deadline_on_final_poll.osc_started);

        // Oscillator becomes ready at `+2_000 us` (allowed to enable) vs `+2_001 us` (rejected before `enable()`):
        let mut osc_at_2000 = CompletionScheduleSource {
            now_us: 10_000,
            osc_ready_at_us: Some(12_000),
            poll_complete_us: &[12_000, 12_000, 12_000],
            words: &[1, 2, 3],
            idx: 0,
            osc_started: false,
            enabled: false,
            disabled: false,
        };
        assert_eq!(
            collect_bounded_boot_entropy(&mut osc_at_2000, 2_000, BOOT_ENTROPY_MAX_POLLS),
            Ok([2, 3])
        );
        assert!(osc_at_2000.disabled);

        let mut osc_late_2001 = CompletionScheduleSource {
            now_us: 10_000,
            osc_ready_at_us: Some(12_001),
            poll_complete_us: &[12_001, 12_001, 12_001],
            words: &[1, 2, 3],
            idx: 0,
            osc_started: false,
            enabled: false,
            disabled: false,
        };
        assert_eq!(
            collect_bounded_boot_entropy(&mut osc_late_2001, 2_000, BOOT_ENTROPY_MAX_POLLS),
            Err(BootEntropyError::DeadlineExceeded)
        );
        assert_eq!(
            osc_late_2001.idx, 0,
            "RNG must never be enabled after oscillator deadline expiry"
        );
        assert!(osc_late_2001.disabled);

        // Pre-loop entry check when poll 3 would start at `+2_001 us`: stops after 2 polls.
        let exact_script = [
            BootEntropyPoll::Ready(0x1111_0001),
            BootEntropyPoll::Ready(0x2222_0002),
            BootEntropyPoll::Ready(0x3333_0003),
        ];
        let mut exact_late = ScriptedEntropySource::new(10_000, 1_001, &exact_script);
        assert_eq!(
            collect_bounded_boot_entropy(&mut exact_late, 2_000, BOOT_ENTROPY_MAX_POLLS),
            Err(BootEntropyError::DeadlineExceeded)
        );
        assert_eq!(exact_late.poll_calls, 2);
        assert!(!exact_late.is_enabled);
        assert_eq!(exact_late.disable_calls, 1);

        // 2a. Never-ready dedicated oscillator (`HSI48RDY == 0` forever, upstream of RNG enable):
        //     never calls `enable()` or `poll_word()`, aborts at `deadline_us` (and under a stalled
        //     monotonic clock at `max_polls`), and gates the oscillator back off via `disable()`.
        let mut osc_never_ready =
            ScriptedEntropySource::with_osc_delay(10_000, 500, u32::MAX, &exact_script);
        assert_eq!(
            collect_bounded_boot_entropy(&mut osc_never_ready, 2_000, BOOT_ENTROPY_MAX_POLLS),
            Err(BootEntropyError::DeadlineExceeded)
        );
        assert_eq!(osc_never_ready.osc_ready_checks, 5);
        assert_eq!(osc_never_ready.enable_calls, 0);
        assert_eq!(osc_never_ready.poll_calls, 0);
        assert!(!osc_never_ready.osc_started);
        assert_eq!(osc_never_ready.disable_calls, 1);

        let mut osc_stalled_clock =
            ScriptedEntropySource::with_osc_delay(10_000, 0, u32::MAX, &exact_script);
        assert_eq!(
            collect_bounded_boot_entropy(&mut osc_stalled_clock, 2_000, 16),
            Err(BootEntropyError::DeadlineExceeded)
        );
        assert_eq!(osc_stalled_clock.osc_ready_checks, 16);
        assert_eq!(osc_stalled_clock.enable_calls, 0);
        assert_eq!(osc_stalled_clock.poll_calls, 0);
        assert!(!osc_stalled_clock.osc_started);
        assert_eq!(osc_stalled_clock.disable_calls, 1);

        // 2b. Never-ready peripheral (`DRDY == 0` forever after oscillator ready): aborts at finite
        //     `deadline_us` and under a stalled monotonic clock at `max_polls`.
        let mut never_ready = ScriptedEntropySource::new(10_000, 500, &[]);
        assert_eq!(
            collect_bounded_boot_entropy(&mut never_ready, 2_000, BOOT_ENTROPY_MAX_POLLS),
            Err(BootEntropyError::DeadlineExceeded)
        );
        assert_eq!(never_ready.poll_calls, 5);
        assert!(!never_ready.is_enabled);
        assert_eq!(never_ready.disable_calls, 1);

        let mut stalled_clock = ScriptedEntropySource::new(10_000, 0, &[]);
        assert_eq!(
            collect_bounded_boot_entropy(&mut stalled_clock, 2_000, 16),
            Err(BootEntropyError::DeadlineExceeded)
        );
        assert_eq!(stalled_clock.poll_calls, 16);
        assert!(!stalled_clock.is_enabled);
        assert_eq!(stalled_clock.disable_calls, 1);

        // 3. Transient hardware fault mid-stream clears partial pre-fault words, resets up to
        //    `BOOT_ENTROPY_MAX_RESETS` (`3`), and discards the first post-reset conditioning word:
        let transient_fault_script = [
            BootEntropyPoll::Ready(0x0101_0101),
            BootEntropyPoll::Ready(0x0202_0202),
            BootEntropyPoll::HardwareFault,
            BootEntropyPoll::HardwareFault,
            BootEntropyPoll::HardwareFault,
            BootEntropyPoll::Ready(0x9999_0000),
            BootEntropyPoll::Ready(0xDEAD_1234),
            BootEntropyPoll::Ready(0xBEEF_5678),
        ];
        let mut recovered = ScriptedEntropySource::new(5_000, 50, &transient_fault_script);
        assert_eq!(
            collect_bounded_boot_entropy(&mut recovered, 2_000, BOOT_ENTROPY_MAX_POLLS),
            Ok([0xDEAD_1234, 0xBEEF_5678])
        );
        assert_eq!(recovered.reset_calls, BOOT_ENTROPY_MAX_RESETS);
        assert!(!recovered.is_enabled);
        assert_eq!(recovered.disable_calls, 1);

        // 4. Persistent hardware fault (`SEIS`/`CEIS` never clears): aborts after `BOOT_ENTROPY_MAX_RESETS`
        //    (`3` resets, failing on 4th fault) well inside the startup deadline, and disables RNG.
        let persistent_faults = [
            BootEntropyPoll::HardwareFault,
            BootEntropyPoll::HardwareFault,
            BootEntropyPoll::HardwareFault,
            BootEntropyPoll::HardwareFault,
            BootEntropyPoll::Ready(0x1111_2222),
        ];
        let mut faulted = ScriptedEntropySource::new(5_000, 50, &persistent_faults);
        assert_eq!(
            collect_bounded_boot_entropy(&mut faulted, 2_000, BOOT_ENTROPY_MAX_POLLS),
            Err(BootEntropyError::HardwareFault)
        );
        assert_eq!(faulted.reset_calls, BOOT_ENTROPY_MAX_RESETS);
        assert_eq!(faulted.poll_calls, BOOT_ENTROPY_MAX_RESETS + 1);
        assert!(!faulted.is_enabled);
        assert_eq!(faulted.disable_calls, 1);

        // 5. Stuck-at-zero and consecutive-duplicate continuous RNG test failures:
        for bad_script in [
            &[
                BootEntropyPoll::Ready(0),
                BootEntropyPoll::Ready(1),
                BootEntropyPoll::Ready(2),
            ][..],
            &[
                BootEntropyPoll::Ready(7),
                BootEntropyPoll::Ready(0),
                BootEntropyPoll::Ready(2),
            ][..],
            &[
                BootEntropyPoll::Ready(0xCAFE_0001),
                BootEntropyPoll::Ready(0xCAFE_0001),
                BootEntropyPoll::Ready(0xCAFE_0002),
            ][..],
            &[
                BootEntropyPoll::Ready(0xCAFE_0001),
                BootEntropyPoll::Ready(0xCAFE_0002),
                BootEntropyPoll::Ready(0xCAFE_0002),
            ][..],
        ] {
            let mut stuck = ScriptedEntropySource::new(1_000, 10, bad_script);
            assert_eq!(
                collect_bounded_boot_entropy(&mut stuck, 2_000, BOOT_ENTROPY_MAX_POLLS),
                Err(BootEntropyError::StuckOutput)
            );
            assert!(!stuck.is_enabled);
            assert_eq!(stuck.disable_calls, 1);
        }
    }

    // spec: wire-link / Pure `#![no_std]` MCU wire trunk endpoint state machine
    #[test]
    fn legacy_wire_v2_and_v3_peers_fail_closed_at_mcu_endpoint_while_wire_v4_interoperates() {
        let mut ep = McuTrunkEndpoint::<4>::new();
        let mut cbuf = [0u8; MAX_WIRE_FRAME_LEN];
        let _ = ep.encode_hello(0, &mut cbuf).unwrap();

        // Legacy Wire v2 (`version = 2`, `schema_hash = 0xa64a_ee57`), Wire v3 (`version = 3`,
        // `schema_hash = 0x0181_faa8`), and Wire v4 (`version = 4`, `schema_hash = 0x1895_2364`)
        // Ping, Hello, and Command frames must all fail closed before postcard decoding
        // (`schema_mismatch_count += 1`, zero `valid_frames`, zero `pending_pong_count`,
        // `peer_hello == None`, `latest_command == None`).
        let legacy_cases: [(u8, u32, &[u8]); 5] = [
            (2, 0xa64a_ee57, &[0x01, 0x01, 0xA0, 0x8D, 0x06]), // Wire v2 PingFrame
            (2, 0xa64a_ee57, &[0x02, 0x02, 0xD7, 0xDC, 0xAA, 0x9B]), // Wire v2 HelloFrame prefix
            (2, 0xa64a_ee57, &[0x00, 0x01, 0xA0, 0x8D, 0x06, 0x01]), // Wire v2 Command(HoldPosition)
            (3, 0x0181_faa8, &[0x01, 0x02, 0xA0, 0x8D, 0x06]),       // Wire v3 PingFrame
            (4, 0x1895_2364, &[0x01, 0x03, 0xA0, 0x8D, 0x06]),       // Wire v4 PingFrame
        ];
        for (idx, (legacy_ver, legacy_hash, payload)) in legacy_cases.iter().enumerate() {
            let wire = encode_raw_payload_with_header(
                *legacy_ver,
                WireDirection::CompanionToMcu.as_byte(),
                *legacy_hash,
                payload,
                &mut cbuf,
            )
            .unwrap();
            let step = ep.ingest_rx_bytes(10_000 + (idx as u64) * 1_000, wire);
            assert_eq!(step.valid_frames, 0);
            assert_eq!(step.schema_mismatches, 1);
            assert_eq!(step.latest_command, None);
            assert_eq!(step.latest_transport_rx_mcu_us, None);
            assert!(!ep.has_pending_pong());
            assert_eq!(ep.peer_hello(), None);
        }
        assert_eq!(ep.schema_mismatch_count(), 5);
        assert_eq!(ep.crc_error_count(), 0);

        // Legacy Wire v5 (`version = 5`, `schema_hash = 0xc61c_8db9`) fails closed too.
        let v5_ping = encode_raw_payload_with_header(
            5,
            WireDirection::CompanionToMcu.as_byte(),
            0xc61c_8db9,
            &[0x01, 0x07, 0x0A],
            &mut cbuf,
        )
        .unwrap();
        let v5_rej = ep.ingest_rx_bytes(16_000, v5_ping);
        assert_eq!(v5_rej.schema_mismatches, 1);
        assert_eq!(v5_rej.valid_frames, 0);
        assert_eq!(ep.schema_mismatch_count(), 6);
        assert_eq!(ep.crc_error_count(), 0);

        // Upgraded Wire v8 (`WIRE_PROTOCOL_VERSION == 8`) Command with matching `mcu_session_nonce`
        // and relative `source_age_us` succeeds.
        assert_eq!(WIRE_PROTOCOL_VERSION, 8);
        let v6_cmd = CompanionCommand {
            seq: 1,
            mcu_session_nonce: ep.session_nonce(),
            producer_mcu_us: 20_000,
            source_age_us: 295_000,
            mode: CompanionMode::TeleopVelocity {
                vx_m_s: 1.0,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
        };
        let v6_wire = encode_companion_frame(&CompanionFrame::Command(v6_cmd), &mut cbuf).unwrap();
        let v6_step = ep.ingest_rx_bytes(20_000, v6_wire);
        assert_eq!(v6_step.valid_frames, 1);
        assert_eq!(v6_step.schema_mismatches, 0);
        assert_eq!(v6_step.latest_command, Some((20_000, v6_cmd)));

        // McuTrunkEndpoint::encode_telemetry must also reject inconsistent (domain, param_status).
        let mut bad_telem = sample_telemetry(25_000, 0, 0);
        bad_telem.param_status = ParamLoadStatus::CorruptUnrecovered;
        assert_eq!(
            ep.encode_telemetry(bad_telem, &mut cbuf),
            Err(EncodeError::SerializeFailure)
        );
    }

    // spec: wire-link / Current-MCU-session command binding across boot, reset, and reseed
    #[test]
    fn mismatched_mcu_session_nonce_rejected_after_boot_reset_reseed_and_old_hello() {
        let mut ep = McuTrunkEndpoint::<4>::with_session_nonce(0x1111_0001);
        let mut cbuf = [0u8; MAX_WIRE_FRAME_LEN];

        // 1. After boot: old-session command (wrong nonce) is ignored without advancing seq or
        //    refreshing liveness/rx_frames_ok, even when preceded by a queued companion Hello.
        let old_hello = HelloFrame::current(0xCAFE_0001);
        let h_step = ep.ingest_rx_bytes(
            10_000,
            encode_companion_frame(&CompanionFrame::Hello(old_hello), &mut cbuf).unwrap(),
        );
        assert_eq!(h_step.hellos_received, 1);
        assert_eq!(ep.rx_frames_ok(), 1);

        let wrong_boot_cmd = CompanionCommand {
            seq: 500,
            mcu_session_nonce: 0xDEAD_BEEF,
            producer_mcu_us: 149_000,
            source_age_us: 0,
            mode: CompanionMode::HoldPosition,
        };
        let wrong_step = ep.ingest_rx_bytes(
            150_000,
            encode_companion_frame(&CompanionFrame::Command(wrong_boot_cmd), &mut cbuf).unwrap(),
        );
        assert_eq!(wrong_step, TrunkRxStep::default());
        assert_eq!(ep.rx_frames_ok(), 1);
        assert_eq!(ep.replayed_commands(), 0);

        // A valid current-session command with seq = 1 (smaller than rejected seq = 500!) succeeds,
        // proving the rejected command did NOT advance `last_cmd_seq`.
        let valid_cmd = CompanionCommand {
            seq: 1,
            mcu_session_nonce: 0x1111_0001,
            producer_mcu_us: 151_000,
            source_age_us: 0,
            mode: CompanionMode::HoldPosition,
        };
        let ok_step = ep.ingest_rx_bytes(
            151_000,
            encode_companion_frame(&CompanionFrame::Command(valid_cmd), &mut cbuf).unwrap(),
        );
        assert_eq!(ok_step.valid_frames, 1);
        assert_eq!(ok_step.latest_command, Some((151_000, valid_cmd)));
        assert_eq!(ok_step.latest_transport_rx_mcu_us, Some(151_000));

        // 2. After `reset()`: nonce advances to 0x1111_0002; old 0x1111_0001 command is rejected
        //    even after another companion Hello, and new 0x1111_0002 seq = 1 succeeds.
        ep.reset();
        assert_eq!(ep.session_nonce(), 0x1111_0002);
        let _ = ep.ingest_rx_bytes(
            149_500,
            encode_companion_frame(&CompanionFrame::Hello(old_hello), &mut cbuf).unwrap(),
        );
        let stale_after_reset = CompanionCommand {
            seq: 99,
            mcu_session_nonce: 0x1111_0001,
            producer_mcu_us: 149_000,
            source_age_us: 0,
            mode: CompanionMode::HoldPosition,
        };
        assert_eq!(
            ep.ingest_rx_bytes(
                150_000,
                encode_companion_frame(&CompanionFrame::Command(stale_after_reset), &mut cbuf)
                    .unwrap(),
            ),
            TrunkRxStep::default()
        );
        let recovered_after_reset = CompanionCommand {
            seq: 1,
            mcu_session_nonce: 0x1111_0002,
            producer_mcu_us: 160_000,
            source_age_us: 0,
            mode: CompanionMode::HoldPosition,
        };
        let rec_step = ep.ingest_rx_bytes(
            160_000,
            encode_companion_frame(&CompanionFrame::Command(recovered_after_reset), &mut cbuf)
                .unwrap(),
        );
        assert_eq!(
            rec_step.latest_command,
            Some((160_000, recovered_after_reset))
        );

        // 3. After `reseed_session_nonce(0x3333_0003)`: previous 0x1111_0002 is rejected and
        //    0x3333_0003 seq = 1 is accepted.
        ep.reseed_session_nonce(0x3333_0003);
        assert_eq!(
            ep.ingest_rx_bytes(
                170_000,
                encode_companion_frame(&CompanionFrame::Command(recovered_after_reset), &mut cbuf)
                    .unwrap(),
            ),
            TrunkRxStep::default()
        );
        let reseeded_cmd = CompanionCommand {
            seq: 1,
            mcu_session_nonce: 0x3333_0003,
            producer_mcu_us: 171_000,
            source_age_us: 0,
            mode: CompanionMode::Disarmed,
        };
        let reseeded_step = ep.ingest_rx_bytes(
            171_000,
            encode_companion_frame(&CompanionFrame::Command(reseeded_cmd), &mut cbuf).unwrap(),
        );
        assert_eq!(reseeded_step.latest_command, Some((171_000, reseeded_cmd)));
    }

    // spec: wire-link / Wire v6 16-axis fixed-LE JointBus framing and high-speed trunk support
    #[test]
    fn mcu_trunk_endpoint_encodes_joint_telemetry_round_trip() {
        let mut ep = McuTrunkEndpoint::<4>::new();
        let jt = JointTelemetry {
            uptime_us: 123_456,
            active_mask: 0x0FFF,
            pos_le: [0x11; 32],
            vel_le: [0x22; 32],
            trq_le: [0x33; 32],
            kp_scale: [0x44; 16],
            kd_scale: [0x55; 16],
            vbus_mv: [19_400, 19_350],
            temp_c: [32; 16],
            fault: [0; 16],
        };
        let mut out = [0u8; MAX_WIRE_FRAME_LEN];
        let wire = ep.encode_joint_telemetry(jt, &mut out).unwrap();
        assert!(wire.len() <= MAX_WIRE_FRAME_LEN);
        assert_eq!(decode_mcu_frame(wire), Ok(McuFrame::JointTelemetry(jt)));
    }

    // spec: wire-link / Wire v7 one-shot ArmRequest frame, MCU Pong echo check, and wrapping Hello arm-seq floor
    #[test]
    fn mcu_trunk_arm_request_nonce_wrapping_floor_hello_and_pong_echo_history() {
        let mut ep = McuTrunkEndpoint::<4>::with_session_nonce(0x4444_0001);
        let mut cbuf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut out = [0u8; MAX_WIRE_FRAME_LEN];

        // 1. Before any Pong, matches_recent_sent_pong is false.
        assert!(!ep.matches_recent_sent_pong(100_000, 1, 100_000));
        assert_eq!(ep.last_arm_seq(), None);

        // Send Ping seq 7 -> encode Pong at t3 = 100_000.
        let ping_w = encode_companion_frame(
            &CompanionFrame::Ping(PingFrame {
                ping_seq: 7,
                t1_companion_tx_us: 99_000,
            }),
            &mut cbuf,
        )
        .unwrap();
        let _ = ep.ingest_rx_bytes(99_900, ping_w);
        let _ = ep.encode_next_pong(100_000, &mut out).unwrap().unwrap();

        // Exact inclusive 1_000_000 us window, future t3 rejection, and unmatched tuple rejection.
        assert!(ep.matches_recent_sent_pong(100_000, 7, 100_000));
        assert!(ep.matches_recent_sent_pong(1_100_000, 7, 100_000));
        assert!(!ep.matches_recent_sent_pong(1_100_001, 7, 100_000));
        assert!(!ep.matches_recent_sent_pong(99_999, 7, 100_000));
        assert!(!ep.matches_recent_sent_pong(100_000, 8, 100_000));
        assert!(!ep.matches_recent_sent_pong(100_000, 7, 100_001));

        // 2. Wrong-nonce ArmRequest is dropped silently without updating liveness, rx_frames_ok,
        //    last_arm_seq, or latest_arm_request.
        let ok_before = ep.rx_frames_ok();
        let wrong_nonce = ArmRequestFrame {
            seq: 50,
            mcu_session_nonce: 0x9999_9999,
            timestamp_us: 120_000,
            sync_ping_seq: 7,
            sync_t3_mcu_us: 100_000,
        };
        let wrong_step = ep.ingest_rx_bytes(
            120_000,
            encode_companion_frame(&CompanionFrame::ArmRequest(wrong_nonce), &mut cbuf).unwrap(),
        );
        assert_eq!(wrong_step, TrunkRxStep::default());
        assert_eq!(ep.rx_frames_ok(), ok_before);
        assert_eq!(ep.last_arm_seq(), None);

        // 3. Valid ArmRequest seq 16 advances last_arm_seq, sets latest_arm_request, NEVER sets
        //    latest_command, and is advertised in McuFrame::Hello.
        let arm_16 = ArmRequestFrame {
            seq: 16,
            mcu_session_nonce: 0x4444_0001,
            timestamp_us: 125_000,
            sync_ping_seq: 7,
            sync_t3_mcu_us: 100_000,
        };
        let step_16 = ep.ingest_rx_bytes(
            125_000,
            encode_companion_frame(&CompanionFrame::ArmRequest(arm_16), &mut cbuf).unwrap(),
        );
        assert_eq!(step_16.latest_arm_request, Some((125_000, arm_16)));
        assert_eq!(step_16.latest_command, None);
        assert_eq!(step_16.valid_frames, 1);
        assert_eq!(ep.last_arm_seq(), Some(16));

        let hello_wire = ep.encode_hello(126_000, &mut out).unwrap();
        assert_eq!(
            decode_mcu_frame(hello_wire).unwrap(),
            McuFrame::Hello(HelloFrame::current_with_arm_seq(0x4444_0001, Some(16)))
        );

        // 4. Stale sequences 1..=16 (including after > 200 ms silence and after a new companion
        //    Hello) are rejected without updating liveness or latest_arm_request, and new companion
        //    Hello clears sent-Pong history while preserving last_arm_seq = Some(16).
        let new_comp_hello = HelloFrame::current(0xCAFE_0002);
        let _ = ep.ingest_rx_bytes(
            500_000,
            encode_companion_frame(&CompanionFrame::Hello(new_comp_hello), &mut cbuf).unwrap(),
        );
        assert!(!ep.matches_recent_sent_pong(500_000, 7, 100_000));
        assert_eq!(ep.last_arm_seq(), Some(16));

        let ok_before_stale = ep.rx_frames_ok();
        for stale_seq in 1..=16u32 {
            let stale_req = ArmRequestFrame {
                seq: stale_seq,
                ..arm_16
            };
            let s = ep.ingest_rx_bytes(
                510_000,
                encode_companion_frame(&CompanionFrame::ArmRequest(stale_req), &mut cbuf).unwrap(),
            );
            assert_eq!(s.latest_arm_request, None);
            assert_eq!(s.latest_transport_rx_mcu_us, None);
            assert_eq!(s.valid_frames, 0);
            assert_eq!(s.replayed_arm_requests, 1);
        }
        assert_eq!(ep.rx_frames_ok(), ok_before_stale);
        assert_eq!(ep.replayed_arm_requests(), 16);

        // Seq 17 advances cleanly.
        let arm_17 = ArmRequestFrame { seq: 17, ..arm_16 };
        let s17 = ep.ingest_rx_bytes(
            520_000,
            encode_companion_frame(&CompanionFrame::ArmRequest(arm_17), &mut cbuf).unwrap(),
        );
        assert_eq!(s17.latest_arm_request, Some((520_000, arm_17)));
        assert_eq!(ep.last_arm_seq(), Some(17));

        // 5. Wrapping half-range at u32::MAX -> 0 -> 1:
        let mid = 0x8000_0000u32;
        let _ = ep.ingest_rx_bytes(
            525_000,
            encode_companion_frame(
                &CompanionFrame::ArmRequest(ArmRequestFrame { seq: mid, ..arm_16 }),
                &mut cbuf,
            )
            .unwrap(),
        );
        let _ = ep.ingest_rx_bytes(
            526_000,
            encode_companion_frame(
                &CompanionFrame::ArmRequest(ArmRequestFrame {
                    seq: u32::MAX,
                    ..arm_16
                }),
                &mut cbuf,
            )
            .unwrap(),
        );
        assert_eq!(ep.last_arm_seq(), Some(u32::MAX));

        let s0 = ep.ingest_rx_bytes(
            527_000,
            encode_companion_frame(
                &CompanionFrame::ArmRequest(ArmRequestFrame { seq: 0, ..arm_16 }),
                &mut cbuf,
            )
            .unwrap(),
        );
        assert_eq!(s0.latest_arm_request.map(|(_, r)| r.seq), Some(0));
        for dup in [0u32, u32::MAX] {
            let sd = ep.ingest_rx_bytes(
                528_000,
                encode_companion_frame(
                    &CompanionFrame::ArmRequest(ArmRequestFrame { seq: dup, ..arm_16 }),
                    &mut cbuf,
                )
                .unwrap(),
            );
            assert_eq!(sd.latest_arm_request, None);
            assert_eq!(sd.replayed_arm_requests, 1);
        }
        let s1 = ep.ingest_rx_bytes(
            529_000,
            encode_companion_frame(
                &CompanionFrame::ArmRequest(ArmRequestFrame { seq: 1, ..arm_16 }),
                &mut cbuf,
            )
            .unwrap(),
        );
        assert_eq!(s1.latest_arm_request.map(|(_, r)| r.seq), Some(1));

        // 6. Sent-Pong eviction fails closed when > SENT_PONG_HISTORY_CAP Pongs are sent,
        //    while 40 Pongs across 1 s at 40 Hz still retain Pong 1.
        let base_t = 1_000_000u64;
        for i in 1..=40u32 {
            let t = base_t + u64::from(i - 1) * 25_000;
            let pw = encode_companion_frame(
                &CompanionFrame::Ping(PingFrame {
                    ping_seq: i,
                    t1_companion_tx_us: t,
                }),
                &mut cbuf,
            )
            .unwrap();
            let _ = ep.ingest_rx_bytes(t, pw);
            let _ = ep.encode_next_pong(t, &mut out).unwrap().unwrap();
        }
        assert!(ep.matches_recent_sent_pong(base_t + 975_000, 1, base_t));
        for i in 41..=(SENT_PONG_HISTORY_CAP as u32 + 1) {
            let t = base_t + u64::from(i - 1) * 10_000;
            let pw = encode_companion_frame(
                &CompanionFrame::Ping(PingFrame {
                    ping_seq: i,
                    t1_companion_tx_us: t,
                }),
                &mut cbuf,
            )
            .unwrap();
            let _ = ep.ingest_rx_bytes(t, pw);
            let _ = ep.encode_next_pong(t, &mut out).unwrap().unwrap();
        }
        assert!(!ep.matches_recent_sent_pong(base_t + 600_000, 1, base_t));
        let last_i = SENT_PONG_HISTORY_CAP as u32 + 1;
        let last_t = base_t + u64::from(last_i - 1) * 10_000;
        assert!(ep.matches_recent_sent_pong(last_t, last_i, last_t));

        // 7. reseed_session_nonce and reset both clear last_arm_seq and sent_pongs.
        ep.reseed_session_nonce(0x5555_0002);
        assert_eq!(ep.last_arm_seq(), None);
        assert!(!ep.matches_recent_sent_pong(last_t, last_i, last_t));

        let pw = encode_companion_frame(
            &CompanionFrame::Ping(PingFrame {
                ping_seq: 99,
                t1_companion_tx_us: 2_000_000,
            }),
            &mut cbuf,
        )
        .unwrap();
        let _ = ep.ingest_rx_bytes(2_000_000, pw);
        let _ = ep.encode_next_pong(2_000_000, &mut out).unwrap().unwrap();
        assert!(ep.matches_recent_sent_pong(2_000_000, 99, 2_000_000));
        ep.reset();
        assert_eq!(ep.last_arm_seq(), None);
        assert!(!ep.matches_recent_sent_pong(2_000_000, 99, 2_000_000));
    }

    // spec: wire-link / Wire v8 read-only ParamSnapshot frame and McuTelemetry arm_blockers
    #[test]
    fn mcu_trunk_endpoint_queues_param_snapshot_via_hello_coalesces_changes_and_preserves_pong_priority()
     {
        use crate::{ParamSnapshot, ParamSnapshotValues};

        let make_snap = |generation: u32, yaw_kp: f32| ParamSnapshot {
            session_nonce: 0, // Must be stamped once by endpoint at TX
            param_status: ParamLoadStatus::Loaded,
            generation,
            values: Some(ParamSnapshotValues {
                gyro_bias_rad_s: [0.0; 3],
                accel_bias_m_s2: [0.0; 3],
                accel_scale: [1.0; 3],
                imu_rotation: 1,
                vehicle_domain: 1,
                actuator_pwm_hz: 50,
                rc_receiver_mode: 2,
                rc_policy: 0,
                trunk_baud: 0,
                gains: [
                    0.50, 0.35, 0.45, 0.52, 2.0, 0.2, 0.15, 4.5, 0.15, yaw_kp, 6.0, 2.0, 0.3, 0.25,
                    1.5, 4.0, 1.5, 0.35, 0.3, 0.2,
                ],
            }),
        };

        let mut out = [0u8; MAX_WIRE_FRAME_LEN];
        let mut cbuf = [0u8; MAX_WIRE_FRAME_LEN];

        // 1. Unconfigured endpoint emits zero ParamSnapshots across boot and 1 Hz Hello.
        let mut bare = McuTrunkEndpoint::<4>::with_session_nonce(0x1111_0001);
        assert!(!bare.has_pending_param_snapshot());
        let (w, used) = bare.encode_next_outbound(10_000, None, &mut out).unwrap();
        assert!(!used);
        assert!(matches!(
            decode_mcu_frame(w.unwrap()),
            Ok(McuFrame::Hello(_))
        ));
        assert!(!bare.has_pending_param_snapshot());
        assert_eq!(
            bare.encode_next_outbound(10_000, None, &mut out),
            Ok((None, false))
        );
        let (w2, _) = bare
            .encode_next_outbound(10_000 + DEFAULT_HELLO_INTERVAL_US, None, &mut out)
            .unwrap();
        assert!(matches!(
            decode_mcu_frame(w2.unwrap()),
            Ok(McuFrame::Hello(_))
        ));
        assert_eq!(
            bare.encode_next_outbound(10_000 + DEFAULT_HELLO_INTERVAL_US, None, &mut out),
            Ok((None, false))
        );

        // 2. Priority order: Pong > due Hello > pending ParamSnapshot > Telemetry.
        let mut ep = McuTrunkEndpoint::<4>::with_session_nonce(0x2222_0001);
        let snap1 = make_snap(1, 0.25);
        ep.set_param_snapshot(snap1);
        assert!(ep.has_pending_param_snapshot());

        let ping = encode_companion_frame(
            &CompanionFrame::Ping(PingFrame {
                ping_seq: 41,
                t1_companion_tx_us: 5_000,
            }),
            &mut cbuf,
        )
        .unwrap();
        let _ = ep.ingest_rx_bytes(10_000, ping);
        let telem = sample_telemetry(10_000, 0, 0);

        let (f1, u1) = ep
            .encode_next_outbound(10_000, Some(telem), &mut out)
            .unwrap();
        assert!(!u1);
        assert!(matches!(decode_mcu_frame(f1.unwrap()), Ok(McuFrame::Pong(p)) if p.ping_seq == 41));

        let (f2, u2) = ep
            .encode_next_outbound(10_000, Some(telem), &mut out)
            .unwrap();
        assert!(!u2);
        assert!(matches!(
            decode_mcu_frame(f2.unwrap()),
            Ok(McuFrame::Hello(h)) if h.session_nonce == 0x2222_0001
        ));

        let (f3, u3) = ep
            .encode_next_outbound(10_000, Some(telem), &mut out)
            .unwrap();
        assert!(!u3);
        let expected_s1 = ParamSnapshot {
            session_nonce: 0x2222_0001,
            ..snap1
        };
        assert_eq!(
            decode_mcu_frame(f3.unwrap()),
            Ok(McuFrame::ParamSnapshot(expected_s1))
        );
        assert!(!ep.has_pending_param_snapshot());

        let (f4, u4) = ep
            .encode_next_outbound(10_000, Some(telem), &mut out)
            .unwrap();
        assert!(u4);
        assert!(matches!(
            decode_mcu_frame(f4.unwrap()),
            Ok(McuFrame::Telemetry(_))
        ));

        // Re-installing identical bitwise content does not re-queue a duplicate send.
        ep.set_param_snapshot(snap1);
        assert!(!ep.has_pending_param_snapshot());

        // 3. Delayed 1 Hz Hello + coincident set_param_snapshot change coalesce into ONE follow-up.
        let snap2 = make_snap(2, 0.35);
        ep.set_param_snapshot(snap2);
        assert!(ep.has_pending_param_snapshot());
        let delayed_hello_us = 10_000 + DEFAULT_HELLO_INTERVAL_US + 250_000;
        let (h_wire, u_h) = ep
            .encode_next_outbound(delayed_hello_us, Some(telem), &mut out)
            .unwrap();
        assert!(!u_h);
        assert!(matches!(
            decode_mcu_frame(h_wire.unwrap()),
            Ok(McuFrame::Hello(_))
        ));

        let (p_wire, u_p) = ep
            .encode_next_outbound(delayed_hello_us, Some(telem), &mut out)
            .unwrap();
        assert!(!u_p);
        assert_eq!(
            decode_mcu_frame(p_wire.unwrap()),
            Ok(McuFrame::ParamSnapshot(ParamSnapshot {
                session_nonce: 0x2222_0001,
                ..snap2
            }))
        );
        assert!(!ep.has_pending_param_snapshot());
        // Next poll goes straight to Telemetry (no second duplicate ParamSnapshot).
        let (t_wire, u_t) = ep
            .encode_next_outbound(delayed_hello_us, Some(telem), &mut out)
            .unwrap();
        assert!(u_t);
        assert!(matches!(
            decode_mcu_frame(t_wire.unwrap()),
            Ok(McuFrame::Telemetry(_))
        ));

        // 4. reseed_session_nonce clears pending snapshot so Hello(new) precedes ParamSnapshot(new).
        let snap3 = make_snap(3, 0.45);
        ep.set_param_snapshot(snap3);
        ep.reseed_session_nonce(0x2222_0002);
        assert!(!ep.has_pending_param_snapshot());
        let (rh, _) = ep
            .encode_next_outbound(delayed_hello_us + 1_000, Some(telem), &mut out)
            .unwrap();
        assert!(matches!(
            decode_mcu_frame(rh.unwrap()),
            Ok(McuFrame::Hello(h)) if h.session_nonce == 0x2222_0002
        ));
        assert!(ep.has_pending_param_snapshot());
        let (rp, _) = ep
            .encode_next_outbound(delayed_hello_us + 1_000, Some(telem), &mut out)
            .unwrap();
        assert_eq!(
            decode_mcu_frame(rp.unwrap()),
            Ok(McuFrame::ParamSnapshot(ParamSnapshot {
                session_nonce: 0x2222_0002,
                ..snap3
            }))
        );

        // 5. Invalid payload clears pending on SerializeFailure so telemetry is not wedged, while
        //    OutputBufferTooSmall preserves pending for retry.
        ep.set_param_snapshot(ParamSnapshot {
            session_nonce: 0,
            param_status: ParamLoadStatus::Loaded,
            generation: 4,
            values: None, // inconsistent -> SerializeFailure
        });
        assert!(ep.has_pending_param_snapshot());
        assert_eq!(
            ep.encode_next_outbound(delayed_hello_us + 2_000, Some(telem), &mut out),
            Err(EncodeError::SerializeFailure)
        );
        assert!(!ep.has_pending_param_snapshot());

        ep.set_param_snapshot(snap1);
        let mut tiny = [0u8; 8];
        assert_eq!(
            ep.encode_next_outbound(delayed_hello_us + 3_000, Some(telem), &mut tiny),
            Err(EncodeError::OutputBufferTooSmall)
        );
        assert!(ep.has_pending_param_snapshot());
        // Drain snap1 with full buffer so pending clears.
        let _ = ep
            .encode_next_outbound(delayed_hello_us + 3_000, Some(telem), &mut out)
            .unwrap();
        assert!(!ep.has_pending_param_snapshot());

        // 6. Bitwise change detection catches single-field perturbations across every active field
        //    group and status/generation change, while treating identical None/None as unchanged.
        let base_vals = snap1.values.unwrap();
        let single_field_variants = [
            ParamSnapshotValues {
                gyro_bias_rad_s: [
                    -0.0,
                    base_vals.gyro_bias_rad_s[1],
                    base_vals.gyro_bias_rad_s[2],
                ],
                ..base_vals
            },
            ParamSnapshotValues {
                accel_bias_m_s2: [
                    base_vals.accel_bias_m_s2[0] + 0.01,
                    base_vals.accel_bias_m_s2[1],
                    base_vals.accel_bias_m_s2[2],
                ],
                ..base_vals
            },
            ParamSnapshotValues {
                accel_scale: [
                    base_vals.accel_scale[0] + 0.01,
                    base_vals.accel_scale[1],
                    base_vals.accel_scale[2],
                ],
                ..base_vals
            },
            ParamSnapshotValues {
                imu_rotation: 0,
                ..base_vals
            },
            ParamSnapshotValues {
                vehicle_domain: 2,
                ..base_vals
            },
            ParamSnapshotValues {
                actuator_pwm_hz: 400,
                ..base_vals
            },
            ParamSnapshotValues {
                rc_receiver_mode: 1,
                ..base_vals
            },
            ParamSnapshotValues {
                rc_policy: 1,
                ..base_vals
            },
            ParamSnapshotValues {
                trunk_baud: 1,
                ..base_vals
            },
            ParamSnapshotValues {
                gains: {
                    let mut g = base_vals.gains;
                    g[19] += 0.05;
                    g
                },
                ..base_vals
            },
        ];
        for (idx, variant) in single_field_variants.into_iter().enumerate() {
            ep.set_param_snapshot(snap1);
            if ep.has_pending_param_snapshot() {
                let _ = ep
                    .encode_next_outbound(
                        delayed_hello_us + 4_000 + idx as u64,
                        Some(telem),
                        &mut out,
                    )
                    .unwrap();
            }
            assert!(!ep.has_pending_param_snapshot());
            let changed = ParamSnapshot {
                values: Some(variant),
                ..snap1
            };
            ep.set_param_snapshot(changed);
            assert!(
                ep.has_pending_param_snapshot(),
                "single-field change #{idx} must re-queue snapshot"
            );
            let _ = ep
                .encode_next_outbound(delayed_hello_us + 5_000 + idx as u64, Some(telem), &mut out)
                .unwrap();
            assert!(!ep.has_pending_param_snapshot());
        }

        // Non-Loaded (None, None) status change queues; re-installing identical non-Loaded does not.
        let unprov = ParamSnapshot {
            session_nonce: 0,
            param_status: ParamLoadStatus::FlashReadFailed,
            generation: 0,
            values: None,
        };
        let corrupt = ParamSnapshot {
            session_nonce: 0,
            param_status: ParamLoadStatus::CorruptUnrecovered,
            generation: 0,
            values: None,
        };
        ep.set_param_snapshot(unprov);
        assert!(ep.has_pending_param_snapshot());
        let _ = ep
            .encode_next_outbound(delayed_hello_us + 6_000, Some(telem), &mut out)
            .unwrap();
        assert!(!ep.has_pending_param_snapshot());
        ep.set_param_snapshot(unprov);
        assert!(!ep.has_pending_param_snapshot());
        ep.set_param_snapshot(corrupt);
        assert!(ep.has_pending_param_snapshot());
        let _ = ep
            .encode_next_outbound(delayed_hello_us + 6_001, Some(telem), &mut out)
            .unwrap();
        assert!(!ep.has_pending_param_snapshot());
    }
}
