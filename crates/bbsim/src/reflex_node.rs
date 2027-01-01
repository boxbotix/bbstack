// SPDX-License-Identifier: Apache-2.0 OR MIT

//! The workspace's one simulated MCU: the firmware's `no_std` endpoints, its per-tick input step
//! and 6-DOF physics behind raw byte streams.

use crate::joint_plant::{JOINT_BUS_PERIOD_US, JointPlant, JointPlantError};
use crate::physics::{MAX_TOTAL_STEP_US, SitlConfig, SitlVehicle};
use bbcore::{
    BoardRotation, BootParamState, BootParamStatus, CommandMux, DomainGains, ImuSample,
    ImuTelemetryTracker, JointBusCommand, JointBusTelemetry, JointOutputMode,
    LEGGED_STATIONARY_JOINT_VEL_RAD_S, LEGGED_STATIONARY_MAX_AGE_US, LeggedPostureSupervisor,
    LeggedSupervisorConfig, LeggedSupervisorOutput, MuxOutput, NetworkArmReject, NetworkArmRequest,
    ParamBlock, RcPolicy, RcReceiverMode, SafeEnvelope, StationaryDetector, TrunkBaudProfile,
    domain_actuator_config,
};
use bbcrsf::{
    CRSF_MAX_PACKET_LEN, CRSF_NUM_CHANNELS, CRSF_TICKS_MID, McuRcEndpoint, RcChannelMap,
    RcPhysicalBus, encode_rc_channels,
};
use bbwire::{
    ArmRequestFrame, CompanionCommand, DEFAULT_PENDING_PONGS, JointTelemetry, MAX_JOINTS,
    MAX_WIRE_FRAME_LEN, McuTelemetry, McuTrunkEndpoint, VehicleDomain,
};

/// Deterministic `SplitMix64` PRNG for reproducible multi-seed fault campaigns without extra deps.
#[derive(Debug, Clone, Copy)]
pub struct SplitMix64 {
    state: u64,
}

impl SplitMix64 {
    pub const fn new(seed: u64) -> Self {
        Self { state: seed }
    }

    pub fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    pub fn next_range(&mut self, upper_exclusive: u64) -> u64 {
        if upper_exclusive <= 1 {
            0
        } else {
            self.next_u64() % upper_exclusive
        }
    }
}
/// Virtual 1 kHz STM32 reflex loop: `bbwire::McuTrunkEndpoint`, `bbcrsf::McuRcEndpoint` feeding
/// `CommandMux::update_crsf` directly in arrival order, `bbcore::reflex::step_inputs` and optional
/// [`SitlVehicle`] physics, fed and drained as raw byte streams the way `firmware/bbpilot` is.
#[derive(Debug)]
pub struct VirtualReflexNode {
    domain: VehicleDomain,
    boot_params: BootParamState,
    wire_trunk: McuTrunkEndpoint<DEFAULT_PENDING_PONGS>,
    rc: McuRcEndpoint,
    /// Newest companion command since the last tick, like the firmware's `COMPANION_CMD_WATCH`.
    latest_cmd: Option<(u64, CompanionCommand)>,
    /// Pending one-shot companion arm request since the last tick, like `ARM_REQUEST_SIGNAL`.
    latest_arm_request: Option<(u64, ArmRequestFrame)>,
    /// Most recent `CommandMux::request_network_arm` evaluation outcome, if any arm request ran.
    last_arm_outcome: Option<Result<(), NetworkArmReject>>,
    /// Newest companion command ever decoded, with its MCU receive time.
    last_command: Option<(u64, CompanionCommand)>,
    /// Newest unsent telemetry, like the firmware's `TELEMETRY_WATCH`.
    pending_telemetry: Option<McuTelemetry>,
    /// Newest unsent `200 Hz` wire [`JointTelemetry`] queued from an attached [`JointPlant`].
    pending_joint_telemetry: Option<JointTelemetry>,
    /// Highest accepted `JointBusTelemetry::uptime_us` from an attached [`JointPlant`].
    last_valid_jt_uptime_us: Option<u64>,
    /// Highest MCU uptime timestamp emitted in `McuTelemetry` or `JointTelemetry`, used solely on
    /// wire TX to skip a `JointTelemetry` frame strictly older than telemetry already sent.
    last_emitted_telem_uptime_us: Option<u64>,
    mux: CommandMux,
    legged_supervisor: Option<LeggedPostureSupervisor>,
    joint_plant: Option<Box<dyn JointPlant>>,
    joint_telemetry: JointBusTelemetry,
    custom_joint_telemetry: bool,
    plant_imu_tracker: ImuTelemetryTracker,
    plant_last_valid_quat: Option<[f32; 4]>,
    last_valid_plant_imu_us: Option<u64>,
    last_joint_bus_us: Option<u64>,
    imu_fault_count: u32,
    last_legged_output: Option<LeggedSupervisorOutput>,
    stationary: StationaryDetector,
    physics: Option<SitlVehicle>,
    tick: u32,
    last_step_us: Option<u64>,
    last_loop_dt_us: u16,
    max_loop_dt_us: u16,
}

const fn encode_vehicle_domain(domain: VehicleDomain) -> u8 {
    match domain {
        VehicleDomain::Quadcopter => 0,
        VehicleDomain::Rover => 1,
        VehicleDomain::SurfaceBoat => 2,
        VehicleDomain::Biped => 3,
        VehicleDomain::Quadruped => 4,
    }
}

fn build_active_boot_params(domain: VehicleDomain, rc_policy: RcPolicy) -> BootParamState {
    let actuator_config = domain_actuator_config(domain);
    let trunk_baud = match domain {
        VehicleDomain::Biped | VehicleDomain::Quadruped => TrunkBaudProfile::HighSpeed3M,
        _ => TrunkBaudProfile::Standard921k6,
    };
    let active_params = ParamBlock {
        gyro_bias_rad_s: [0.0; 3],
        accel_bias_m_s2: [0.0; 3],
        accel_scale: [1.0; 3],
        imu_rotation: BoardRotation::Identity,
        actuator_pwm_hz: u16::try_from(actuator_config.pwm_hz())
            .expect("domain actuator PWM frequency fits in u16"),
        vehicle_domain: encode_vehicle_domain(domain),
        rc_receiver_mode: RcReceiverMode::CrsfFullDuplex,
        rc_policy,
        gains: DomainGains::SEED_DEFAULTS,
        trunk_baud,
    };
    BootParamState {
        active_params,
        actuator_config,
        status: BootParamStatus::Loaded {
            generation: 1,
            formatted_fresh: false,
            corrupt_slots_skipped: 0,
        },
    }
}

impl VirtualReflexNode {
    pub fn new(domain: VehicleDomain) -> Self {
        Self::with_rc_policy(domain, RcPolicy::Required)
    }

    pub fn with_rc_policy(domain: VehicleDomain, rc_policy: RcPolicy) -> Self {
        let boot_params = build_active_boot_params(domain, rc_policy);
        Self::from_boot_params_inner(domain, boot_params)
    }

    fn from_boot_params_inner(domain: VehicleDomain, boot_params: BootParamState) -> Self {
        let mux = CommandMux::from_boot_params(&boot_params);
        let legged_supervisor = mux
            .domain()
            .and_then(LeggedSupervisorConfig::default_for_domain)
            .map(LeggedPostureSupervisor::new);
        let joint_telemetry = match mux.domain() {
            Some(VehicleDomain::Biped) => JointBusTelemetry {
                active_mask: 0x1FFF,
                vbus_mv: [11_400, 0],
                ..JointBusTelemetry::empty()
            },
            Some(VehicleDomain::Quadruped) => JointBusTelemetry {
                active_mask: 0x0FFF,
                vbus_mv: [19_500, 19_500],
                ..JointBusTelemetry::empty()
            },
            _ => JointBusTelemetry::empty(),
        };
        let mut wire_trunk = McuTrunkEndpoint::new();
        wire_trunk.set_param_snapshot(boot_params.to_wire_snapshot());
        Self {
            domain,
            boot_params,
            wire_trunk,
            // A provisioned fixed CRSF bus: the simulator models no receiver auto-scan.
            rc: McuRcEndpoint::new_fixed(RcPhysicalBus::CrsfFullDuplex),
            latest_cmd: None,
            latest_arm_request: None,
            last_arm_outcome: None,
            last_command: None,
            pending_telemetry: None,
            pending_joint_telemetry: None,
            last_valid_jt_uptime_us: None,
            last_emitted_telem_uptime_us: None,
            mux,
            legged_supervisor,
            joint_plant: None,
            joint_telemetry,
            custom_joint_telemetry: false,
            plant_imu_tracker: ImuTelemetryTracker::new(),
            plant_last_valid_quat: None,
            last_valid_plant_imu_us: None,
            last_joint_bus_us: None,
            imu_fault_count: 0,
            last_legged_output: None,
            stationary: StationaryDetector::new(),
            physics: None,
            tick: 0,
            last_step_us: None,
            last_loop_dt_us: 1_000,
            max_loop_dt_us: 0,
        }
    }

    /// Creates a legged [`VirtualReflexNode`] coupled to a `200 Hz` [`JointPlant`] (such as
    /// [`crate::UdpJointPlant`]) and domain-matched [`LeggedSupervisorConfig`].
    pub fn with_joint_plant(
        domain: VehicleDomain,
        rc_policy: RcPolicy,
        supervisor_config: LeggedSupervisorConfig,
        mut plant: Box<dyn JointPlant>,
    ) -> Result<Self, JointPlantError> {
        if !matches!(domain, VehicleDomain::Biped | VehicleDomain::Quadruped) {
            return Err(JointPlantError::NonLeggedDomain);
        }
        if supervisor_config.domain() != domain {
            return Err(JointPlantError::DomainMismatch);
        }
        let initial_jt = plant
            .read_telemetry()
            .unwrap_or_else(|_| JointBusTelemetry::empty());
        let mut node = Self::with_rc_policy(domain, rc_policy);
        node.legged_supervisor = Some(LeggedPostureSupervisor::new(supervisor_config));
        node.joint_telemetry = initial_jt;
        node.custom_joint_telemetry = true;
        node.joint_plant = Some(plant);
        Ok(node)
    }

    /// Creates a [`VirtualReflexNode`] coupled to a deterministic 6-DOF [`SitlVehicle`] so
    /// [`Self::step_1khz`] integrates multi-domain dynamics and populates live `McuTelemetry`
    /// attitude, angular rates, and specific-force acceleration.
    pub fn with_physics(domain: VehicleDomain, config: SitlConfig) -> Self {
        Self::with_physics_and_rc_policy(domain, RcPolicy::Required, config)
    }

    pub fn with_physics_and_rc_policy(
        domain: VehicleDomain,
        rc_policy: RcPolicy,
        config: SitlConfig,
    ) -> Self {
        let mut node = Self::with_rc_policy(domain, rc_policy);
        node.physics = Some(SitlVehicle::new(domain, config));
        node
    }

    fn reconcile_active_param_snapshot(&mut self) {
        if !matches!(self.boot_params.status, BootParamStatus::Loaded { .. }) {
            return;
        }
        let Some(effective_domain) = self.mux.domain() else {
            return;
        };
        let effective_rc_policy = self.mux.rc_policy();
        let expected_domain_raw = encode_vehicle_domain(effective_domain);
        if self.boot_params.active_params.vehicle_domain != expected_domain_raw
            || self.boot_params.active_params.rc_policy != effective_rc_policy
        {
            let actuator_config = domain_actuator_config(effective_domain);
            self.boot_params.actuator_config = actuator_config;
            self.boot_params.active_params.vehicle_domain = expected_domain_raw;
            self.boot_params.active_params.actuator_pwm_hz =
                u16::try_from(actuator_config.pwm_hz())
                    .expect("domain actuator PWM frequency fits in u16");
            self.boot_params.active_params.trunk_baud = match effective_domain {
                VehicleDomain::Biped | VehicleDomain::Quadruped => TrunkBaudProfile::HighSpeed3M,
                _ => TrunkBaudProfile::Standard921k6,
            };
            self.boot_params.active_params.rc_policy = effective_rc_policy;
            self.pending_telemetry = None;
            self.wire_trunk
                .set_param_snapshot(self.boot_params.to_wire_snapshot());
        }
    }

    fn is_vehicle_stationary(&self, now_us: u64) -> bool {
        let joints_stationary = if let Some(sup) = self.legged_supervisor.as_ref() {
            self.joint_telemetry.is_stationary(
                sup.config().joint_mask(),
                LEGGED_STATIONARY_JOINT_VEL_RAD_S,
                now_us,
                LEGGED_STATIONARY_MAX_AGE_US,
            )
        } else {
            true
        };
        self.stationary.is_stationary(now_us) && joints_stationary
    }

    fn is_telemetry_vehicle_stationary(
        &self,
        stationary: &StationaryDetector,
        now_us: u64,
    ) -> bool {
        let joints_stationary = match self.mux.domain() {
            Some(domain @ (VehicleDomain::Biped | VehicleDomain::Quadruped)) => {
                self.legged_supervisor.as_ref().is_some_and(|sup| {
                    sup.config().domain() == domain
                        && self.joint_telemetry.is_stationary(
                            sup.config().joint_mask(),
                            LEGGED_STATIONARY_JOINT_VEL_RAD_S,
                            now_us,
                            LEGGED_STATIONARY_MAX_AGE_US,
                        )
                })
            }
            _ => true,
        };
        stationary.is_stationary(now_us) && joints_stationary
    }

    pub const fn domain(&self) -> VehicleDomain {
        self.domain
    }

    pub const fn physics(&self) -> Option<&SitlVehicle> {
        self.physics.as_ref()
    }

    pub fn physics_mut(&mut self) -> Option<&mut SitlVehicle> {
        self.physics.as_mut()
    }

    pub const fn mux(&self) -> &CommandMux {
        &self.mux
    }

    pub fn mux_mut(&mut self) -> &mut CommandMux {
        &mut self.mux
    }

    /// Sets explicit simulated [`JointBusTelemetry`] (e.g. VBUS sag, moving or stale joints) for
    /// legged supervisor and stationary-gating tests.
    pub fn set_joint_telemetry(&mut self, telemetry: JointBusTelemetry) {
        self.joint_telemetry = telemetry;
        self.custom_joint_telemetry = true;
    }

    /// Most recent post-mux [`LeggedSupervisorOutput`] evaluated by [`Self::step_1khz`], if this
    /// node is configured for a legged domain (`Biped` or `Quadruped`).
    pub const fn last_legged_output(&self) -> Option<LeggedSupervisorOutput> {
        self.last_legged_output
    }

    pub const fn crc_error_count(&self) -> u32 {
        self.wire_trunk
            .crc_error_count()
            .saturating_add(self.rc.rx_error_count())
    }

    pub const fn schema_mismatch_count(&self) -> u32 {
        self.wire_trunk.schema_mismatch_count()
    }

    pub const fn wrong_direction_count(&self) -> u32 {
        self.wire_trunk.wrong_direction_count()
    }

    pub const fn replayed_commands(&self) -> u32 {
        self.wire_trunk.replayed_commands()
    }

    pub const fn replayed_arm_requests(&self) -> u32 {
        self.wire_trunk.replayed_arm_requests()
    }

    pub const fn last_arm_outcome(&self) -> Option<Result<(), NetworkArmReject>> {
        self.last_arm_outcome
    }

    pub fn take_last_arm_outcome(&mut self) -> Option<Result<(), NetworkArmReject>> {
        self.last_arm_outcome.take()
    }

    pub const fn is_stationary(&self, now_us: u64) -> bool {
        self.stationary.is_stationary(now_us)
    }

    pub const fn wire_trunk(&self) -> &McuTrunkEndpoint<DEFAULT_PENDING_PONGS> {
        &self.wire_trunk
    }

    pub fn wire_trunk_mut(&mut self) -> &mut McuTrunkEndpoint<DEFAULT_PENDING_PONGS> {
        &mut self.wire_trunk
    }

    pub const fn max_loop_dt_us(&self) -> u16 {
        self.max_loop_dt_us
    }

    /// The newest telemetry sample queued for the companion and not yet sent, if any.
    pub const fn pending_telemetry(&self) -> Option<McuTelemetry> {
        self.pending_telemetry
    }

    /// The newest `200 Hz` [`JointTelemetry`] sample queued for the companion and not yet sent.
    pub const fn pending_joint_telemetry(&self) -> Option<JointTelemetry> {
        self.pending_joint_telemetry
    }

    /// Latest [`JointBusTelemetry`] snapshot visible to the legged posture supervisor.
    pub const fn joint_telemetry(&self) -> &JointBusTelemetry {
        &self.joint_telemetry
    }

    /// The newest companion command fed so far, with its MCU receive time, if any.
    pub const fn last_command(&self) -> Option<(u64, CompanionCommand)> {
        self.last_command
    }

    pub const fn rx_wire_ok(&self) -> u32 {
        self.wire_trunk.rx_frames_ok()
    }

    pub const fn rx_wire_overflows(&self) -> u32 {
        self.wire_trunk.rx_overflows()
    }

    /// Feeds one companion UART RX chunk stamped at MCU time `rx_us`, as the firmware's
    /// `ingest_uart_rx_chunk` does: only the newest decoded command and pending one-shot arm
    /// request are kept until the next tick.
    pub fn feed_companion_bytes(&mut self, rx_us: u64, bytes: &[u8]) {
        let step = self.wire_trunk.ingest_rx_bytes(rx_us, bytes);
        if let Some(latest) = step.latest_command {
            self.last_command = Some(latest);
            self.latest_cmd = Some(latest);
        }
        if let Some(latest_arm) = step.latest_arm_request {
            self.latest_arm_request = Some(latest_arm);
        }
    }

    /// Feeds one RC receiver RX chunk (CRSF on the fixed full-duplex bus) stamped at `rx_us`,
    /// applying every decoded snapshot directly to [`CommandMux::update_crsf`] in wire arrival
    /// order as the firmware's `ingest_rc_rx_chunk` does.
    pub fn feed_rc_bytes(&mut self, rx_us: u64, bytes: &[u8]) {
        let _ = self.rc.ingest_rx_bytes(rx_us, bytes, |snap| {
            self.mux
                .update_crsf(snap.to_crsf_input(&RcChannelMap::AETR_DEFAULT));
        });
    }

    /// Advances the 1 kHz reflex loop to MCU time `now_us` through the firmware's shared input
    /// step, integrates physics, and queues `McuTelemetry` every fourth tick (250 Hz).
    pub fn step_1khz(&mut self, now_us: u64) -> (MuxOutput, SafeEnvelope) {
        let dt_u64 = self
            .last_step_us
            .and_then(|prev| now_us.checked_sub(prev))
            .unwrap_or(1_000);
        let dt_u16 = u16::try_from(dt_u64).unwrap_or(u16::MAX);
        self.last_step_us = Some(now_us);
        self.last_loop_dt_us = dt_u16;
        self.max_loop_dt_us = self.max_loop_dt_us.max(dt_u16);

        if let Some(sim) = self.physics.as_ref() {
            let s = sim.state();
            self.stationary.record_poll(
                now_us,
                Some(ImuSample {
                    gyro_rad_s: s.body_rates_rad_s,
                    accel_m_s2: s.accel_body_m_s2,
                    temp_c: 25.0,
                }),
            );
        } else if self.joint_plant.is_none() {
            self.stationary.record_poll(now_us, None);
        }

        if self.legged_supervisor.is_some() && !self.custom_joint_telemetry {
            self.joint_telemetry.uptime_us = now_us;
        }
        let vehicle_stationary = self.is_vehicle_stationary(now_us);
        let latest_arm = self.latest_arm_request.take().map(|(arm_rx_us, req)| {
            let clock_locked = self.wire_trunk.matches_recent_sent_pong(
                now_us,
                req.sync_ping_seq,
                req.sync_t3_mcu_us,
            );
            (
                arm_rx_us,
                NetworkArmRequest {
                    seq: req.seq,
                    timestamp_us: req.timestamp_us,
                    clock_locked,
                    vehicle_stationary,
                },
            )
        });

        let legged_pair = self
            .legged_supervisor
            .as_mut()
            .map(|sup| (sup, &self.joint_telemetry));
        let step = bbcore::reflex::step_inputs_with_legged(
            &mut self.mux,
            core::iter::empty(),
            self.latest_cmd.take(),
            latest_arm,
            legged_pair,
            now_us,
        );
        let out = step.mux_out;
        let arm_outcome = step.arm_outcome;
        self.last_legged_output = step.legged;
        if arm_outcome.is_some() {
            self.last_arm_outcome = arm_outcome;
        }
        let env = out.safe_envelope();

        // 200 Hz JointBus cycle (every 5th 1 kHz tick): write command, advance plant for base
        // IMU state, then read joint snapshot exclusively through JointBus::read_telemetry.
        if self.tick.is_multiple_of(5)
            && let Some(plant) = self.joint_plant.as_mut()
        {
            let bus_dt_us = self
                .last_joint_bus_us
                .map_or(JOINT_BUS_PERIOD_US, |prev| now_us.saturating_sub(prev))
                .min(MAX_TOTAL_STEP_US);
            self.last_joint_bus_us = Some(now_us);
            let bus_cmd = step
                .legged
                .map_or_else(JointBusCommand::torque_off, |o| o.command);

            let cycle_res = plant
                .write_command(&bus_cmd)
                .and_then(|()| plant.step_plant(now_us, bus_dt_us))
                .and_then(|imu| plant.read_telemetry().map(|jt| (imu, jt)));

            let mut failed = false;
            match cycle_res {
                Ok((imu, jt)) => {
                    let mut kp_scale = [0.0f32; MAX_JOINTS];
                    let mut kd_scale = [0.0f32; MAX_JOINTS];
                    if bus_cmd.mode == JointOutputMode::ImpedanceControl {
                        for idx in 0..MAX_JOINTS {
                            if (bus_cmd.active_mask & (1u16 << idx)) != 0 {
                                kp_scale[idx] = bus_cmd.targets[idx].kp_scale;
                                kd_scale[idx] = bus_cmd.targets[idx].kd_scale;
                            }
                        }
                    }
                    let jt_monotonic_non_future = jt.uptime_us <= now_us
                        && self
                            .last_valid_jt_uptime_us
                            .is_none_or(|prev| jt.uptime_us >= prev);
                    if jt_monotonic_non_future
                        && let Some(wire_jt) = JointTelemetry::from_physical(
                            jt.uptime_us,
                            jt.active_mask,
                            &jt.pos_rad,
                            &jt.vel_rad_s,
                            &jt.trq_nm,
                            &kp_scale,
                            &kd_scale,
                            jt.vbus_mv,
                            jt.temp_c,
                            jt.fault,
                        )
                    {
                        self.last_valid_jt_uptime_us = Some(jt.uptime_us);
                        self.joint_telemetry = jt;
                        self.pending_joint_telemetry = Some(wire_jt);
                        let imu_monotonic_non_future = imu.sample_mcu_us <= now_us
                            && self
                                .last_valid_plant_imu_us
                                .is_none_or(|prev| imu.sample_mcu_us >= prev);
                        if imu.is_valid_sample() && imu_monotonic_non_future {
                            let sample = ImuSample {
                                gyro_rad_s: imu.body_rates_rad_s,
                                accel_m_s2: imu.accel_body_m_s2,
                                temp_c: imu.temp_c,
                            };
                            self.last_valid_plant_imu_us = Some(imu.sample_mcu_us);
                            self.plant_last_valid_quat = Some(imu.quat_wxyz);
                            let _ = self
                                .plant_imu_tracker
                                .record_poll(imu.sample_mcu_us, Some(sample));
                            self.stationary.record_poll(imu.sample_mcu_us, Some(sample));
                        } else {
                            let _ = self.plant_imu_tracker.record_poll(now_us, None);
                            self.stationary.record_poll(now_us, None);
                            self.imu_fault_count = self.imu_fault_count.saturating_add(1);
                        }
                    } else {
                        failed = true;
                    }
                }
                Err(_) => {
                    failed = true;
                }
            }
            if failed {
                self.pending_joint_telemetry = None;
                self.joint_telemetry = JointBusTelemetry::empty();
                let _ = self.plant_imu_tracker.record_poll(now_us, None);
                self.stationary.record_poll(now_us, None);
                self.imu_fault_count = self.imu_fault_count.saturating_add(1);
            }
        }

        let (quat_wxyz, imu, post_step_physics_imu) = if let Some(sim) = &mut self.physics {
            let was_airborne =
                self.domain == VehicleDomain::Quadcopter && sim.state().pos_ned_m[2] < 0.0;
            let _ = sim.step(dt_u64, &env);
            let s = sim.state();
            if was_airborne && s.pos_ned_m[2] >= 0.0 && s.vel_ned_m_s[2] >= 0.0 {
                self.mux.note_touchdown();
            }
            (
                s.quat_wxyz,
                bbwire::ImuTelemetry::Sample {
                    sample_mcu_us: now_us,
                    latest_read_ok: true,
                    body_rates_rad_s: s.body_rates_rad_s,
                    accel_body_m_s2: s.accel_body_m_s2,
                    temp_c: 25.0,
                },
                Some(ImuSample {
                    gyro_rad_s: s.body_rates_rad_s,
                    accel_m_s2: s.accel_body_m_s2,
                    temp_c: 25.0,
                }),
            )
        } else if self.joint_plant.is_some() {
            (
                self.plant_last_valid_quat.unwrap_or([1.0, 0.0, 0.0, 0.0]),
                self.plant_imu_tracker.snapshot(),
                None,
            )
        } else {
            (
                [1.0, 0.0, 0.0, 0.0],
                bbwire::ImuTelemetry::Unavailable,
                None,
            )
        };

        self.tick = self.tick.wrapping_add(1);
        self.reconcile_active_param_snapshot();
        if self.tick.is_multiple_of(4) {
            let mut telem_stationary = self.stationary;
            if let Some(sample) = post_step_physics_imu {
                telem_stationary.record_poll(now_us, Some(sample));
            }
            let telemetry_vehicle_stationary =
                self.is_telemetry_vehicle_stationary(&telem_stationary, now_us);
            self.pending_telemetry = Some(McuTelemetry {
                uptime_us: now_us,
                domain: self.mux.domain(),
                param_status: self.boot_params.status.to_wire(),
                active_authority: out.authority(),
                armed: self.mux.is_armed(),
                arm_blockers: self.mux.arm_blockers(now_us, telemetry_vehicle_stationary),
                quat_wxyz,
                imu,
                imu_fault_count: self.imu_fault_count,
                loop_dt_us: self.last_loop_dt_us,
                max_loop_dt_us: self.max_loop_dt_us,
                failsafe_count: self.mux.transitions().to_mcu_failsafe,
                crc_error_count: self.crc_error_count(),
                schema_mismatch_count: self.schema_mismatch_count(),
            });
        }

        (out, env)
    }

    fn emit_telemetry(
        &mut self,
        telem: McuTelemetry,
        buf: &mut [u8; MAX_WIRE_FRAME_LEN],
        dest: &mut Vec<u8>,
    ) {
        if let Ok(wire) = self.wire_trunk.encode_telemetry(telem, buf) {
            dest.extend_from_slice(wire);
            self.last_emitted_telem_uptime_us = Some(
                self.last_emitted_telem_uptime_us
                    .map_or(telem.uptime_us, |prev| prev.max(telem.uptime_us)),
            );
        }
    }

    fn emit_joint_telemetry_if_monotonic(
        &mut self,
        jt: JointTelemetry,
        buf: &mut [u8; MAX_WIRE_FRAME_LEN],
        dest: &mut Vec<u8>,
    ) {
        if self
            .last_emitted_telem_uptime_us
            .is_none_or(|last_up| jt.uptime_us >= last_up)
            && let Ok(wire) = self.wire_trunk.encode_joint_telemetry(jt, buf)
        {
            dest.extend_from_slice(wire);
            self.last_emitted_telem_uptime_us = Some(jt.uptime_us);
        }
    }

    /// Appends every outbound frame the firmware's TX task would send at MCU time `tx_us`:
    /// `Pong` first, then a due `Hello`, then the newest `McuTelemetry` and `JointTelemetry` in
    /// ascending sample time (`McuTelemetry` first on ties) with original timestamps, skipping any
    /// `JointTelemetry` strictly older than telemetry already sent.
    pub fn poll_companion_tx(&mut self, tx_us: u64, dest: &mut Vec<u8>) {
        self.reconcile_active_param_snapshot();
        let mut buf = [0u8; MAX_WIRE_FRAME_LEN];
        loop {
            match self.wire_trunk.encode_next_outbound(tx_us, None, &mut buf) {
                Ok((Some(wire), _)) => dest.extend_from_slice(wire),
                Ok((None, _)) => break,
                // An unencodable frame is dropped, as the firmware TX task does; stop this poll so
                // a frame that keeps failing cannot spin it.
                Err(_) => {
                    self.pending_telemetry = None;
                    self.pending_joint_telemetry = None;
                    return;
                }
            }
        }
        match (
            self.pending_telemetry.take(),
            self.pending_joint_telemetry.take(),
        ) {
            (Some(telem), Some(jt)) if jt.uptime_us < telem.uptime_us => {
                self.emit_joint_telemetry_if_monotonic(jt, &mut buf, dest);
                self.emit_telemetry(telem, &mut buf, dest);
            }
            (Some(telem), Some(jt)) => {
                self.emit_telemetry(telem, &mut buf, dest);
                self.emit_joint_telemetry_if_monotonic(jt, &mut buf, dest);
            }
            (Some(telem), None) => self.emit_telemetry(telem, &mut buf, dest),
            (None, Some(jt)) => self.emit_joint_telemetry_if_monotonic(jt, &mut buf, dest),
            (None, None) => {}
        }
    }
}

/// Encodes a CRSF `RC_CHANNELS_PACKED` frame in the workspace AETR + arm/override convention:
/// `roll`, `pitch`, `throttle`, `yaw` in CRSF ticks; channel 5 arm and channel 6 override at
/// `1811` (high) or `172` (low).
pub fn crsf_rc_frame(
    roll: u16,
    pitch: u16,
    throttle: u16,
    yaw: u16,
    arm_high: bool,
    override_high: bool,
    out: &mut [u8; CRSF_MAX_PACKET_LEN],
) -> &[u8] {
    let mut ch = [CRSF_TICKS_MID; CRSF_NUM_CHANNELS];
    ch[0] = roll;
    ch[1] = pitch;
    ch[2] = throttle;
    ch[3] = yaw;
    ch[4] = if arm_high { 1811 } else { 172 };
    ch[5] = if override_high { 1811 } else { 172 };
    encode_rc_channels(&ch, out).expect("valid CRSF RC channels")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::joint_plant::PlantImuState;
    use bbcore::{
        COMPANION_TIMEOUT_US, FailsafeAction, MuxCommand, NetworkArmReject, NetworkArmRequest,
        SafeAutonomousDemand, SafeDemand,
    };
    use bbcrsf::{LinkStatistics, encode_link_statistics};
    use bbwire::{
        CompanionFrame, CompanionMode, ControlAuthority, HelloFrame, MAX_COBS_BODY_LEN, McuFrame,
        McuFrameDecoder, PingFrame, PongFrame, WIRE_PROTOCOL_VERSION, WIRE_SCHEMA_HASH,
        WireDirection, encode_companion_frame, encode_mcu_frame, encode_raw_payload_with_header,
    };

    /// One receiver burst: `0x14` link statistics then `0x16` channels, so the RC endpoint's
    /// `300 ms` link-statistics freshness stays satisfied as it is behind a real receiver.
    fn rc_with_stats(
        roll: u16,
        pitch: u16,
        throttle: u16,
        yaw: u16,
        arm_high: bool,
        override_high: bool,
        buf: &mut [u8; CRSF_MAX_PACKET_LEN],
    ) -> Vec<u8> {
        let stats = LinkStatistics {
            uplink_rssi_ant1: 42,
            uplink_rssi_ant2: 44,
            uplink_link_quality: 100,
            uplink_snr_db: 10,
            active_antenna: 0,
            rf_mode: 2,
            uplink_tx_power: 3,
            downlink_rssi: 48,
            downlink_link_quality: 99,
            downlink_snr_db: 9,
        };
        let mut bytes = encode_link_statistics(&stats, buf).unwrap().to_vec();
        bytes.extend_from_slice(crsf_rc_frame(
            roll,
            pitch,
            throttle,
            yaw,
            arm_high,
            override_high,
            buf,
        ));
        bytes
    }

    // spec: crsf-mux / Shared MCU per-tick input ordering for firmware and SITL
    // spec: sitl-physics / Firmware-faithful simulated MCU and closed companion-to-vehicle loop
    #[test]
    fn two_commands_before_one_tick_apply_only_the_newer() {
        // On an RC-optional vehicle a network arm needs a `Disarmed` command seen first (#31), so
        // whether the earlier of two same-tick commands reached the mux is observable.
        let mut node = VirtualReflexNode::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut feed = |node: &mut VirtualReflexNode, seq: u32, t_us: u64, mode: CompanionMode| {
            let frame = CompanionFrame::Command(CompanionCommand {
                seq,
                mcu_session_nonce: 1,
                producer_mcu_us: t_us,
                source_age_us: 0,
                mode,
            });
            node.feed_companion_bytes(t_us, encode_companion_frame(&frame, &mut wire_buf).unwrap());
        };
        let arm_request = |seq: u32, t_us: u64| NetworkArmRequest {
            seq,
            timestamp_us: t_us,
            clock_locked: true,
            vehicle_stationary: true,
        };

        // `Disarmed` then `HoldPosition` in two chunks before one tick: only the hold is applied.
        feed(&mut node, 1, 10_000, CompanionMode::Disarmed);
        feed(&mut node, 2, 10_100, CompanionMode::HoldPosition);
        let _ = node.step_1khz(10_500);
        assert_eq!(
            node.mux_mut()
                .request_network_arm(10_500, arm_request(1, 10_500)),
            Err(NetworkArmReject::MissingPriorDisarmCommand)
        );

        // One command per tick: the `Disarmed` is seen, and the arm is accepted.
        feed(&mut node, 3, 11_000, CompanionMode::Disarmed);
        let _ = node.step_1khz(11_000);
        feed(&mut node, 4, 12_000, CompanionMode::HoldPosition);
        let _ = node.step_1khz(12_000);
        assert_eq!(
            node.mux_mut()
                .request_network_arm(12_000, arm_request(2, 12_000)),
            Ok(())
        );
    }

    fn arm_node_cleanly(node: &mut VirtualReflexNode) {
        let mut crsf_buf = [0u8; CRSF_MAX_PACKET_LEN];
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let stats = LinkStatistics {
            uplink_rssi_ant1: 42,
            uplink_rssi_ant2: 44,
            uplink_link_quality: 100,
            uplink_snr_db: 10,
            active_antenna: 0,
            rf_mode: 2,
            uplink_tx_power: 3,
            downlink_rssi: 48,
            downlink_link_quality: 99,
            downlink_snr_db: 9,
        };
        let hold_frame = CompanionFrame::Command(CompanionCommand {
            seq: 0,
            mcu_session_nonce: 1,
            producer_mcu_us: 1_000,
            source_age_us: 0,
            mode: CompanionMode::HoldPosition,
        });
        node.feed_companion_bytes(
            1_000,
            encode_companion_frame(&hold_frame, &mut wire_buf).unwrap(),
        );
        node.feed_rc_bytes(
            1_000,
            encode_link_statistics(&stats, &mut crsf_buf).unwrap(),
        );
        node.feed_rc_bytes(
            1_000,
            &rc_with_stats(992, 992, 172, 992, false, false, &mut crsf_buf),
        );
        let (_, env0) = node.step_1khz(1_000);
        assert!(!env0.is_armed());
        assert!(env0.is_zero_motion());

        node.feed_rc_bytes(
            2_000,
            &rc_with_stats(992, 992, 172, 992, true, false, &mut crsf_buf),
        );
        let (_, env1) = node.step_1khz(2_000);
        assert!(env1.is_armed());
        for k in 3..=9u64 {
            let _ = node.step_1khz(k * 1_000);
        }
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Seeded 1 kHz multi-fault reflex campaign
    #[test]
    fn aligned_1khz_blackout_200ms_and_teleop_300ms_boundaries_match_spec_literals() {
        let mut node = VirtualReflexNode::new(VehicleDomain::Quadcopter);
        let mut crsf_buf = [0u8; CRSF_MAX_PACKET_LEN];
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        arm_node_cleanly(&mut node);

        // 1. Aligned 1_000 us ticks: command at 10_000 us stays active through 210_000 us
        // (age == 200_000 us) and transitions at 211_000 us (actual age == 201_000 us).
        let auto_frame = CompanionFrame::Command(CompanionCommand {
            seq: 1,
            mcu_session_nonce: 1,
            producer_mcu_us: 10_000,
            source_age_us: 0,
            mode: CompanionMode::AutonomousVelocity {
                vx_m_s: 2.5,
                vy_m_s: -0.5,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.2,
            },
        });
        node.feed_companion_bytes(
            10_000,
            encode_companion_frame(&auto_frame, &mut wire_buf).unwrap(),
        );

        let mut first_failsafe_elapsed_us = None;
        for step in 0..=205u64 {
            let now_us = 10_000 + step * 1_000;
            if step.is_multiple_of(20) {
                node.feed_rc_bytes(
                    now_us,
                    &rc_with_stats(992, 992, 172, 992, true, false, &mut crsf_buf),
                );
            }
            let (out, safe) = node.step_1khz(now_us);
            let elapsed_us = now_us - 10_000;
            if elapsed_us <= 200_000 {
                assert_eq!(out.authority(), ControlAuthority::CompanionAutonomous);
                assert!(matches!(
                    safe.demand(),
                    SafeDemand::CompanionAutonomous(SafeAutonomousDemand::Velocity(v))
                        if v.vx_m_s == 2.5
                ));
            } else {
                assert_eq!(out.authority(), ControlAuthority::McuFailsafe);
                assert!(!safe.is_armed());
                assert!(safe.is_zero_motion());
                if first_failsafe_elapsed_us.is_none() {
                    first_failsafe_elapsed_us = Some(elapsed_us);
                }
            }
        }
        let fs_elapsed = first_failsafe_elapsed_us.expect("must enter McuFailsafe");
        assert_eq!(fs_elapsed, 201_000);
        assert!(fs_elapsed > 200_000 && fs_elapsed <= 200_000 + 1_000);

        // 2. Aligned 1_000 us ticks: re-arm cleanly after on-ground P4 disarm, then verify
        // TeleopVelocity stamped at 300_000 us with live 50 ms Ping heartbeats stays active
        // through 600_000 us (age == 300_000 us), zeroes at 601_000 us (actual age == 301_000 us),
        // and stays zeroed through 750_000 us (age == 450_000 us) even as frozen-timestamp
        // TeleopVelocity frames continue arriving.
        for now_us in (216_000u64..=299_000).step_by(1_000) {
            if now_us == 260_000 {
                let hold = CompanionFrame::Command(CompanionCommand {
                    seq: 2,
                    mcu_session_nonce: 1,
                    producer_mcu_us: now_us,
                    source_age_us: 0,
                    mode: CompanionMode::HoldPosition,
                });
                node.feed_companion_bytes(
                    now_us,
                    encode_companion_frame(&hold, &mut wire_buf).unwrap(),
                );
                node.feed_rc_bytes(
                    now_us,
                    &rc_with_stats(992, 992, 172, 992, false, false, &mut crsf_buf),
                );
            } else if (now_us / 1_000).is_multiple_of(20) {
                node.feed_rc_bytes(
                    now_us,
                    &rc_with_stats(992, 992, 172, 992, true, false, &mut crsf_buf),
                );
            }
            let _ = node.step_1khz(now_us);
        }
        let teleop_frame = CompanionFrame::Command(CompanionCommand {
            seq: 3,
            mcu_session_nonce: 1,
            producer_mcu_us: 300_000,
            source_age_us: 0,
            mode: CompanionMode::TeleopVelocity {
                vx_m_s: 1.5,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: -0.1,
            },
        });
        node.feed_companion_bytes(
            300_000,
            encode_companion_frame(&teleop_frame, &mut wire_buf).unwrap(),
        );

        let mut first_deadman_elapsed_us = None;
        for step in 0..=450u64 {
            let now_us = 300_000 + step * 1_000;
            if step.is_multiple_of(20) {
                node.feed_rc_bytes(
                    now_us,
                    &rc_with_stats(992, 992, 172, 992, true, false, &mut crsf_buf),
                );
            }
            if step > 0 && step.is_multiple_of(50) {
                let ping = CompanionFrame::Ping(PingFrame {
                    ping_seq: step as u32,
                    t1_companion_tx_us: now_us,
                });
                node.feed_companion_bytes(
                    now_us,
                    encode_companion_frame(&ping, &mut wire_buf).unwrap(),
                );
            }
            if step > 0 && step.is_multiple_of(40) {
                let frozen_teleop = CompanionFrame::Command(CompanionCommand {
                    seq: 500 + step as u32,
                    mcu_session_nonce: 1,
                    producer_mcu_us: now_us,
                    source_age_us: now_us - 300_000,
                    mode: CompanionMode::TeleopVelocity {
                        vx_m_s: 1.5,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: -0.1,
                    },
                });
                node.feed_companion_bytes(
                    now_us,
                    encode_companion_frame(&frozen_teleop, &mut wire_buf).unwrap(),
                );
            }
            let (out, safe) = node.step_1khz(now_us);
            let elapsed_us = now_us - 300_000;
            assert_eq!(out.authority(), ControlAuthority::CompanionTeleop);
            if elapsed_us <= 300_000 {
                assert!(!out.teleop_deadman_active());
                assert!(matches!(
                    safe.demand(),
                    SafeDemand::CompanionTeleop(v) if v.vx_m_s == 1.5
                ));
            } else {
                assert!(out.teleop_deadman_active());
                assert!(safe.is_zero_motion());
                if first_deadman_elapsed_us.is_none() {
                    first_deadman_elapsed_us = Some(elapsed_us);
                }
            }
        }
        let dm_elapsed = first_deadman_elapsed_us.expect("must activate teleop deadman");
        assert_eq!(dm_elapsed, 301_000);
        assert!(dm_elapsed > 300_000 && dm_elapsed <= 300_000 + 1_000);
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Seeded 1 kHz multi-fault reflex campaign
    // spec: openspec/specs/wire-link/spec.md#Requirement: MCU health and watchdog telemetry diagnostics
    #[test]
    fn jittered_tick_crossing_200ms_and_300ms_deadlines_and_1tick_override() {
        let mut node = VirtualReflexNode::new(VehicleDomain::Quadcopter);
        let mut crsf_buf = [0u8; CRSF_MAX_PACKET_LEN];
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut tx_bytes = Vec::new();
        let mut rx_dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
        arm_node_cleanly(&mut node);

        // 1. Jittered crossing over 200_000 us: step to 209_500 us (age 199_500 us <= 200_000 us),
        // then inject a 1_750 us jitter tick landing at 211_250 us (actual age 201_250 us),
        // followed by a nominal 1_000 us telemetry tick at 212_250 us.
        let auto_frame = CompanionFrame::Command(CompanionCommand {
            seq: 1,
            mcu_session_nonce: 1,
            producer_mcu_us: 10_000,
            source_age_us: 0,
            mode: CompanionMode::AutonomousVelocity {
                vx_m_s: 2.5,
                vy_m_s: -0.5,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.2,
            },
        });
        node.feed_companion_bytes(
            10_000,
            encode_companion_frame(&auto_frame, &mut wire_buf).unwrap(),
        );

        let mut now_us = 9_000u64;
        let mut first_failsafe_elapsed_us = None;
        for tick in 0..=202u64 {
            let step_dt_us = if tick == 1 {
                500
            } else if tick == 201 {
                1_750
            } else {
                1_000
            };
            now_us += step_dt_us;
            if tick.is_multiple_of(20) {
                node.feed_rc_bytes(
                    now_us,
                    &rc_with_stats(992, 992, 172, 992, true, false, &mut crsf_buf),
                );
            }
            let (out, safe) = node.step_1khz(now_us);
            let elapsed_us = now_us - 10_000;
            assert!(safe.is_all_finite());
            if elapsed_us <= 200_000 {
                assert_eq!(out.authority(), ControlAuthority::CompanionAutonomous);
                assert!(matches!(
                    safe.demand(),
                    SafeDemand::CompanionAutonomous(SafeAutonomousDemand::Velocity(v))
                        if v.vx_m_s == 2.5
                ));
            } else {
                assert_eq!(out.authority(), ControlAuthority::McuFailsafe);
                assert!(!safe.is_armed());
                assert!(safe.is_zero_motion());
                if first_failsafe_elapsed_us.is_none() {
                    assert!(elapsed_us > 200_000 && elapsed_us <= 200_000 + step_dt_us);
                    first_failsafe_elapsed_us = Some(elapsed_us);
                }
            }
        }
        assert_eq!(first_failsafe_elapsed_us, Some(201_250));

        // Downsampled McuTelemetry at 212_250 us retains peak max_loop_dt_us == 1_750 while
        // instantaneous loop_dt_us == 1_000.
        node.poll_companion_tx(now_us, &mut tx_bytes);
        let mut telem = None;
        for &b in &tx_bytes {
            if let Some(Ok(McuFrame::Telemetry(t))) = rx_dec.push_byte(b) {
                telem = Some(t);
            }
        }
        let t = telem.expect("expected McuTelemetry frame");
        assert_eq!(t.loop_dt_us, 1_000);
        assert_eq!(t.max_loop_dt_us, 1_750);
        assert_eq!(t.failsafe_count, 1);

        // 2. Jittered crossing over 300_000 us teleop deadman: cycle arm=false then re-arm at
        // 300_000 us, step to 599_500 us (age 299_500 us <= 300_000 us), then a 1_750 us jitter
        // tick to 601_250 us (actual age 301_250 us), and hold zero motion on 602_250 us.
        let mut cycled_disarm = false;
        while now_us + 1_000 < 300_000 {
            now_us += 1_000;
            if !cycled_disarm && now_us >= 260_000 {
                cycled_disarm = true;
                node.feed_rc_bytes(
                    now_us,
                    &rc_with_stats(992, 992, 172, 992, false, false, &mut crsf_buf),
                );
            } else if !cycled_disarm && (now_us / 1_000).is_multiple_of(20) {
                node.feed_rc_bytes(
                    now_us,
                    &rc_with_stats(992, 992, 172, 992, true, false, &mut crsf_buf),
                );
            }
            let _ = node.step_1khz(now_us);
        }
        // The arm gate needs a fresh companion command already in the mux, and the shared step
        // applies RC before the tick's command (as the board does), so the companion speaks first.
        let pre_arm_hold = CompanionFrame::Command(CompanionCommand {
            seq: 2,
            mcu_session_nonce: 1,
            producer_mcu_us: 299_500,
            source_age_us: 0,
            mode: CompanionMode::HoldPosition,
        });
        node.feed_companion_bytes(
            299_500,
            encode_companion_frame(&pre_arm_hold, &mut wire_buf).unwrap(),
        );
        let _ = node.step_1khz(299_500);
        // Complete the neutral RC-switch arming step (#85) before delivering live TeleopVelocity.
        node.feed_rc_bytes(
            299_750,
            &rc_with_stats(992, 992, 172, 992, true, false, &mut crsf_buf),
        );
        let (arm_out, _) = node.step_1khz(299_750);
        assert!(arm_out.armed);
        now_us = 300_000;
        let teleop_frame = CompanionFrame::Command(CompanionCommand {
            seq: 3,
            mcu_session_nonce: 1,
            producer_mcu_us: 300_000,
            source_age_us: 0,
            mode: CompanionMode::TeleopVelocity {
                vx_m_s: 1.5,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
        });
        node.feed_companion_bytes(
            300_000,
            encode_companion_frame(&teleop_frame, &mut wire_buf).unwrap(),
        );
        node.feed_rc_bytes(
            300_000,
            &rc_with_stats(992, 992, 172, 992, true, false, &mut crsf_buf),
        );
        let (out0, safe0) = node.step_1khz(300_000);
        assert_eq!(out0.authority(), ControlAuthority::CompanionTeleop);
        assert!(matches!(
            safe0.demand(),
            SafeDemand::CompanionTeleop(v) if v.vx_m_s == 1.5
        ));

        let mut cmd_seq: u32 = 3;
        let mut first_deadman_elapsed_us = None;
        for tick in 1..=302u64 {
            let step_dt_us = if tick == 1 {
                500
            } else if tick == 301 {
                1_750
            } else {
                1_000
            };
            now_us += step_dt_us;
            if tick.is_multiple_of(20) {
                node.feed_rc_bytes(
                    now_us,
                    &rc_with_stats(992, 992, 172, 992, true, false, &mut crsf_buf),
                );
            }
            if tick.is_multiple_of(50) {
                cmd_seq = cmd_seq.wrapping_add(1);
                let relay_refresh = CompanionFrame::Command(CompanionCommand {
                    seq: cmd_seq,
                    mcu_session_nonce: 1,
                    producer_mcu_us: now_us,
                    source_age_us: now_us - 300_000,
                    mode: CompanionMode::TeleopVelocity {
                        vx_m_s: 1.5,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                });
                node.feed_companion_bytes(
                    now_us,
                    encode_companion_frame(&relay_refresh, &mut wire_buf).unwrap(),
                );
            }
            let (out, safe) = node.step_1khz(now_us);
            let elapsed_us = now_us - 300_000;
            assert_eq!(out.authority(), ControlAuthority::CompanionTeleop);
            if elapsed_us <= 300_000 {
                assert!(!out.teleop_deadman_active());
                assert!(matches!(
                    safe.demand(),
                    SafeDemand::CompanionTeleop(v) if v.vx_m_s == 1.5
                ));
            } else {
                assert!(out.teleop_deadman_active());
                assert!(safe.is_zero_motion());
                if first_deadman_elapsed_us.is_none() {
                    assert!(elapsed_us > 300_000 && elapsed_us <= 300_000 + step_dt_us);
                    first_deadman_elapsed_us = Some(elapsed_us);
                }
            }
        }
        assert_eq!(first_deadman_elapsed_us, Some(301_250));

        // 3. Hardware DirectCrsfOverride preempts fresh CompanionAutonomous on the VERY SAME tick
        cmd_seq = cmd_seq.wrapping_add(1);
        let auto2 = CompanionFrame::Command(CompanionCommand {
            seq: cmd_seq,
            mcu_session_nonce: 1,
            producer_mcu_us: 603_000,
            source_age_us: 0,
            mode: CompanionMode::AutonomousVelocity {
                vx_m_s: 3.0,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
        });
        node.feed_companion_bytes(
            603_000,
            encode_companion_frame(&auto2, &mut wire_buf).unwrap(),
        );
        let (out_auto, _) = node.step_1khz(603_000);
        assert_eq!(out_auto.authority(), ControlAuthority::CompanionAutonomous);

        node.feed_rc_bytes(
            604_000,
            &rc_with_stats(1811, 992, 992, 992, true, true, &mut crsf_buf),
        );
        let (out_ovr, env_ovr) = node.step_1khz(604_000);
        assert_eq!(out_ovr.authority(), ControlAuthority::DirectCrsfOverride);
        assert!(matches!(
            env_ovr.demand(),
            SafeDemand::DirectCrsf(sticks) if (sticks.roll_norm - 1.0).abs() <= 1e-5
        ));
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Seeded 1 kHz multi-fault reflex campaign
    #[test]
    fn echoed_mcu_frames_and_schema_skew_never_mask_200ms_blackout_failsafe_across_all_domains() {
        for domain in [
            VehicleDomain::Quadcopter,
            VehicleDomain::Rover,
            VehicleDomain::SurfaceBoat,
        ] {
            let mut node = VirtualReflexNode::with_physics(domain, SitlConfig::default());
            let mut crsf_buf = [0u8; CRSF_MAX_PACKET_LEN];
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            arm_node_cleanly(&mut node);

            // Command active forward motion at 10_000 us across all domains
            let auto_frame = CompanionFrame::Command(CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 10_000,
                source_age_us: 0,
                mode: CompanionMode::AutonomousVelocity {
                    vx_m_s: 2.0,
                    vy_m_s: 0.0,
                    vz_m_s: if domain == VehicleDomain::Quadcopter {
                        -1.5
                    } else {
                        0.0
                    },
                    yaw_rate_rad_s: 0.0,
                },
            });
            node.feed_companion_bytes(
                10_000,
                encode_companion_frame(&auto_frame, &mut wire_buf).unwrap(),
            );

            // Cut legitimate CompanionFrame traffic, while flooding UART RX at 250 Hz (every 4 ms)
            // with valid-CRC echoed McuFrame::Telemetry, McuFrame::Pong, McuFrame::Hello, plus
            // UnsupportedVersion and SchemaMismatch frames. None may refresh companion_alive!
            let mut first_failsafe_elapsed_us = None;
            for step in 0..=210u64 {
                let now_us = 10_000 + step * 1_000;
                if step.is_multiple_of(20) {
                    node.feed_rc_bytes(
                        now_us,
                        &rc_with_stats(992, 992, 172, 992, true, false, &mut crsf_buf),
                    );
                }
                if step > 0 && step.is_multiple_of(4) {
                    let echoed_telem = McuFrame::Telemetry(McuTelemetry {
                        uptime_us: now_us,
                        active_authority: ControlAuthority::CompanionAutonomous,
                        domain: Some(domain),
                        param_status: bbwire::ParamLoadStatus::Loaded,
                        armed: true,
                        arm_blockers: 0,
                        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                        imu: bbwire::ImuTelemetry::Unavailable,
                        imu_fault_count: 0,
                        loop_dt_us: 1_000,
                        max_loop_dt_us: 1_000,
                        failsafe_count: 0,
                        crc_error_count: 0,
                        schema_mismatch_count: 0,
                    });
                    node.feed_companion_bytes(
                        now_us,
                        encode_mcu_frame(&echoed_telem, &mut wire_buf).unwrap(),
                    );
                }
                if step > 0 && step.is_multiple_of(20) {
                    let echoed_pong = McuFrame::Pong(PongFrame {
                        ping_seq: step as u32,
                        t1_companion_tx_us: now_us,
                        t2_mcu_rx_us: now_us,
                        t3_mcu_tx_us: now_us,
                    });
                    node.feed_companion_bytes(
                        now_us,
                        encode_mcu_frame(&echoed_pong, &mut wire_buf).unwrap(),
                    );
                    let echoed_hello = McuFrame::Hello(HelloFrame::current(0xDEAD_BEEF));
                    node.feed_companion_bytes(
                        now_us,
                        encode_mcu_frame(&echoed_hello, &mut wire_buf).unwrap(),
                    );
                }
                if step > 0 && step.is_multiple_of(25) {
                    let bad_ver = encode_raw_payload_with_header(
                        WIRE_PROTOCOL_VERSION + 1,
                        WireDirection::CompanionToMcu.as_byte(),
                        WIRE_SCHEMA_HASH,
                        &[0xAA],
                        &mut wire_buf,
                    )
                    .unwrap();
                    node.feed_companion_bytes(now_us, bad_ver);
                    let bad_hash = encode_raw_payload_with_header(
                        WIRE_PROTOCOL_VERSION,
                        WireDirection::CompanionToMcu.as_byte(),
                        WIRE_SCHEMA_HASH ^ 0xDEAD_BEEF,
                        &[0xBB],
                        &mut wire_buf,
                    )
                    .unwrap();
                    node.feed_companion_bytes(now_us, bad_hash);
                }

                let (out, safe) = node.step_1khz(now_us);
                let elapsed_us = now_us - 10_000;
                if elapsed_us <= 200_000 {
                    assert_eq!(out.authority(), ControlAuthority::CompanionAutonomous);
                } else {
                    assert_eq!(out.authority(), ControlAuthority::McuFailsafe);
                    assert!(safe.is_zero_motion());
                    if first_failsafe_elapsed_us.is_none() {
                        first_failsafe_elapsed_us = Some(elapsed_us);
                    }
                }
            }
            assert_eq!(
                first_failsafe_elapsed_us,
                Some(201_000),
                "{domain:?} must engage McuFailsafe at exact 201_000 us despite 250 Hz RX/TX echo and schema skew"
            );
            assert_eq!(
                node.crc_error_count(),
                0,
                "valid-CRC wrong-direction and schema-skew frames must not pollute crc_error_count"
            );
            assert!(node.wrong_direction_count() >= 70);
            assert!(node.schema_mismatch_count() >= 16);
        }
    }

    // spec: sitl-physics / WGS84 local-tangent projection and VirtualReflexNode telemetry coupling
    #[test]
    fn virtual_reflex_node_with_physics_streams_live_telemetry_and_brakes_on_blackout() {
        let mut static_node = VirtualReflexNode::new(VehicleDomain::Rover);
        assert_eq!(static_node.domain(), VehicleDomain::Rover);
        assert!(static_node.physics().is_none());
        assert!(static_node.physics_mut().is_none());
        for t in 1..=4 {
            let _ = static_node.step_1khz(t * 1_000);
        }
        let mut static_tx = Vec::new();
        static_node.poll_companion_tx(4_000, &mut static_tx);
        let mut static_dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
        let static_telem = static_tx
            .iter()
            .find_map(|&b| match static_dec.push_byte(b) {
                Some(Ok(McuFrame::Telemetry(t))) => Some(t),
                _ => None,
            })
            .expect("static node must emit McuTelemetry");
        assert_eq!(static_telem.quat_wxyz, [1.0, 0.0, 0.0, 0.0]);
        assert_eq!(static_telem.imu, bbwire::ImuTelemetry::Unavailable);

        let mut node =
            VirtualReflexNode::with_physics(VehicleDomain::SurfaceBoat, SitlConfig::default());
        assert_eq!(node.domain(), VehicleDomain::SurfaceBoat);
        assert!(node.physics().is_some());
        node.physics_mut().unwrap().set_current_ned_m_s([0.0, 0.8]);

        let mut crsf_buf = [0u8; CRSF_MAX_PACKET_LEN];
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut tx_bytes = Vec::new();
        let mut rx_dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
        arm_node_cleanly(&mut node);

        // 1. Stream 2.0 s (`2_000` ticks) of active `CompanionTeleop` (`vx = 2.5 m/s`, `yaw_rate = 0.6 rad/s`):
        let mut last_active_telem = None;
        for step in 10..=2_010_u64 {
            let now_us = step * 1_000;
            if step.is_multiple_of(20) {
                node.feed_rc_bytes(
                    now_us,
                    &rc_with_stats(992, 992, 172, 992, true, false, &mut crsf_buf),
                );
                let cmd = CompanionFrame::Command(CompanionCommand {
                    seq: step as u32,
                    mcu_session_nonce: 1,
                    producer_mcu_us: now_us,
                    source_age_us: 0,
                    mode: CompanionMode::TeleopVelocity {
                        vx_m_s: 2.5,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.6,
                    },
                });
                node.feed_companion_bytes(
                    now_us,
                    encode_companion_frame(&cmd, &mut wire_buf).unwrap(),
                );
            }
            let _ = node.step_1khz(now_us);
        }

        node.poll_companion_tx(2_010_000, &mut tx_bytes);
        for &b in &tx_bytes {
            if let Some(Ok(McuFrame::Telemetry(t))) = rx_dec.push_byte(b) {
                last_active_telem = Some(t);
            }
        }
        let active_t = last_active_telem.expect("expected live McuTelemetry during teleop");
        assert_eq!(active_t.domain, Some(VehicleDomain::SurfaceBoat));
        assert_eq!(active_t.active_authority, ControlAuthority::CompanionTeleop);
        assert!(active_t.armed);
        assert!(
            active_t.quat_wxyz != [1.0, 0.0, 0.0, 0.0],
            "live physics must update quaternion away from static identity"
        );
        let bbwire::ImuTelemetry::Sample {
            sample_mcu_us: active_sample_us,
            latest_read_ok: active_ok,
            body_rates_rad_s: active_rates,
            accel_body_m_s2: active_accel,
            ..
        } = active_t.imu
        else {
            panic!("expected ImuTelemetry::Sample during live physics");
        };
        assert!(active_ok);
        assert_eq!(active_sample_us, active_t.uptime_us);
        assert!(
            active_rates[2].abs() > 0.2,
            "live physics must report yaw rate in McuTelemetry: {:?}",
            active_rates
        );
        assert!(
            active_accel[1].abs() > 0.2,
            "live physics must report lateral centripetal specific force in McuTelemetry: {:?}",
            active_accel
        );
        let wgs_active = node.physics().unwrap().wgs84_pose();
        assert!(wgs_active.hdg_cdeg > 0 && wgs_active.hdg_cdeg < 36_000);

        // 2. Halt companion traffic (`> 200 ms` blackout) while keeping RC alive (`override == false`)
        //    and keeping the `[0.0, 0.8] m/s` Eastward current active:
        //    `SurfaceBoat` enters `McuFailsafe(FailsafeAction::ZeroThrust)` on tick `2_201` (`201 ms`
        //    after last `2_000_000 us` command), outputs `[0.0; 9]` thrust through `3_201_000 us`,
        //    and auto-disarms (`FailsafeAction::Disarm`) on tick `3_202`, damping yaw rate to `< 0.02`
        //    while passively drifting toward the `[0.0, 0.8] m/s` current!
        tx_bytes.clear();
        let mut last_fs_telem = None;
        for step in 2_011..=7_500_u64 {
            let now_us = step * 1_000;
            if step.is_multiple_of(20) {
                node.feed_rc_bytes(
                    now_us,
                    &rc_with_stats(992, 992, 172, 992, true, false, &mut crsf_buf),
                );
            }
            let (out, safe) = node.step_1khz(now_us);
            if step == 2_500 {
                assert!(out.armed);
                assert_eq!(
                    out.command,
                    MuxCommand::McuFailsafe(FailsafeAction::ZeroThrust)
                );
                assert_eq!(node.physics().unwrap().state().actuators, [0.0; 9]);
                assert!(safe.is_armed());
            }
            if step == 3_202 {
                assert!(!out.armed);
                assert_eq!(out.command, MuxCommand::McuFailsafe(FailsafeAction::Disarm));
            }
        }
        node.poll_companion_tx(7_500_000, &mut tx_bytes);
        for &b in &tx_bytes {
            if let Some(Ok(McuFrame::Telemetry(t))) = rx_dec.push_byte(b) {
                last_fs_telem = Some(t);
            }
        }
        let fs_t = last_fs_telem.expect("expected McuTelemetry after blackout auto-disarm");
        assert_eq!(fs_t.active_authority, ControlAuthority::McuFailsafe);
        assert!(!fs_t.armed);
        assert_eq!(fs_t.failsafe_count, 1);
        let bbwire::ImuTelemetry::Sample {
            body_rates_rad_s: fs_rates,
            ..
        } = fs_t.imu
        else {
            panic!("expected ImuTelemetry::Sample after blackout");
        };
        assert!(
            fs_rates[2].abs() < 0.02,
            "expected damped yaw rate < 0.02 after ZeroThrust coast, got {}",
            fs_rates[2]
        );
        let fs_state = node.physics().unwrap().state();
        assert_eq!(fs_state.actuators, [0.0; 9]);
        assert!(
            (fs_state.vel_ned_m_s[1] - 0.8).abs() < 0.05,
            "SurfaceBoat ZeroThrust -> Disarm must coast passively toward 0.80 m/s East current, got {}",
            fs_state.vel_ned_m_s[1]
        );

        // 3. Adjacent raw CRSF pitch ticks (`990..=994`) around center (`992`) with throttle stick held
        //    at midpoint (`992 -> +0.5`) under `DirectCrsfOverride` on `Rover` and `SurfaceBoat`:
        //    surge/throttle must vary smoothly and monotonically (~`0.00122`/tick) with zero jump!
        for domain in [VehicleDomain::Rover, VehicleDomain::SurfaceBoat] {
            let mut prev_surge: Option<f32> = None;
            for pitch_tick in [990_u16, 991, 992, 993, 994] {
                let mut rc_node = VirtualReflexNode::with_physics(domain, SitlConfig::default());
                arm_node_cleanly(&mut rc_node);
                rc_node.feed_rc_bytes(
                    20_000,
                    &rc_with_stats(992, pitch_tick, 992, 992, true, true, &mut crsf_buf),
                );
                let (_, safe_env) = rc_node.step_1khz(20_000);
                assert_eq!(safe_env.authority(), ControlAuthority::DirectCrsfOverride);
                let st = rc_node.physics().unwrap().state();
                let surge = match domain {
                    VehicleDomain::Rover => st.actuators[1],
                    VehicleDomain::SurfaceBoat => 0.5 * (st.actuators[0] + st.actuators[1]),
                    VehicleDomain::Quadcopter | VehicleDomain::Biped | VehicleDomain::Quadruped => {
                        unreachable!()
                    }
                };
                if pitch_tick == 992 {
                    assert_eq!(surge, 0.0);
                }
                if let Some(prev) = prev_surge {
                    let delta = surge - prev;
                    assert!(
                        delta > 0.000_5 && delta < 0.002_5,
                        "{domain:?} 1-tick CRSF pitch step must be smooth (~0.00122), got {prev} -> {surge} (delta {delta})"
                    );
                }
                prev_surge = Some(surge);
            }
        }

        // 4. Surface pre-arm latch over raw CRSF bytes (`CommandMux::for_domain` -> `SafeEnvelope` -> `SitlVehicle`):
        //    Even with `throttle = 172` (`0.0`), deflected forward (`1811`) or reverse (`172`) pitch on `Rover`
        //    and forward/reverse pitch or differential yaw/roll on `SurfaceBoat` MUST stay disarmed (`[0.0; 9]`
        //    actuators) until neutral (`992`) disarm -> neutral arm is cycled.
        let stats = LinkStatistics {
            uplink_rssi_ant1: 42,
            uplink_rssi_ant2: 44,
            uplink_link_quality: 100,
            uplink_snr_db: 10,
            active_antenna: 0,
            rf_mode: 2,
            uplink_tx_power: 3,
            downlink_rssi: 48,
            downlink_link_quality: 99,
            downlink_snr_db: 9,
        };
        for &(domain, roll_bad, pitch_bad, yaw_bad) in &[
            (VehicleDomain::Rover, 992_u16, 1811_u16, 992_u16),
            (VehicleDomain::Rover, 992, 172, 992),
            (VehicleDomain::SurfaceBoat, 992, 1811, 992),
            (VehicleDomain::SurfaceBoat, 992, 172, 992),
            (VehicleDomain::SurfaceBoat, 1811, 992, 992),
            (VehicleDomain::SurfaceBoat, 992, 992, 172),
        ] {
            let mut guard_node = VirtualReflexNode::with_physics(domain, SitlConfig::default());
            guard_node.feed_rc_bytes(
                1_000,
                encode_link_statistics(&stats, &mut crsf_buf).unwrap(),
            );
            // Clean disarm at `1_000 us`, then attempt to arm with deflected propulsion at `2_000 us`:
            guard_node.feed_rc_bytes(
                1_000,
                &rc_with_stats(992, 992, 172, 992, false, true, &mut crsf_buf),
            );
            let _ = guard_node.step_1khz(1_000);
            guard_node.feed_rc_bytes(
                2_000,
                &rc_with_stats(roll_bad, pitch_bad, 172, yaw_bad, true, true, &mut crsf_buf),
            );
            let (_, env_rej) = guard_node.step_1khz(2_000);
            assert!(
                !env_rej.is_armed(),
                "{domain:?} must reject arming with CRSF (roll={roll_bad}, pitch={pitch_bad}, yaw={yaw_bad})"
            );
            assert_eq!(guard_node.physics().unwrap().state().actuators, [0.0; 9]);

            // Cycling back through neutral disarm -> neutral arm succeeds with zero uncommanded thrust:
            guard_node.feed_rc_bytes(
                3_000,
                &rc_with_stats(992, 992, 992, 992, false, true, &mut crsf_buf),
            );
            let _ = guard_node.step_1khz(3_000);
            guard_node.feed_rc_bytes(
                4_000,
                &rc_with_stats(992, 992, 992, 992, true, true, &mut crsf_buf),
            );
            let (_, env_ok) = guard_node.step_1khz(4_000);
            assert!(env_ok.is_armed());
            assert_eq!(guard_node.physics().unwrap().state().actuators, [0.0; 9]);
        }
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Seeded 1 kHz multi-fault reflex campaign
    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn airborne_rc_loss_rc_policy_and_quad_level_descent_touchdown_disarm() {
        let mut crsf_buf = [0u8; CRSF_MAX_PACKET_LEN];
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];

        // 1. Quadcopter under RcPolicy::Required: climb to altitude under CompanionAutonomous,
        //    cut CRSF while keeping companion healthy -> enters LevelDescent (> 150 ms) without
        //    midair motor cut, descends smoothly to z == 0.0, and disarms immediately on touchdown!
        let mut quad_req =
            VirtualReflexNode::with_physics(VehicleDomain::Quadcopter, SitlConfig::default());
        arm_node_cleanly(&mut quad_req);
        for step in 10..=1_500_u64 {
            let now_us = step * 1_000;
            if step.is_multiple_of(20) {
                quad_req.feed_rc_bytes(
                    now_us,
                    &rc_with_stats(992, 992, 172, 992, true, false, &mut crsf_buf),
                );
                let climb = CompanionFrame::Command(CompanionCommand {
                    seq: step as u32,
                    mcu_session_nonce: 1,
                    producer_mcu_us: now_us,
                    source_age_us: 0,
                    mode: CompanionMode::AutonomousVelocity {
                        vx_m_s: 0.0,
                        vy_m_s: 0.0,
                        vz_m_s: -2.0,
                        yaw_rate_rad_s: 0.0,
                    },
                });
                quad_req.feed_companion_bytes(
                    now_us,
                    encode_companion_frame(&climb, &mut wire_buf).unwrap(),
                );
            }
            let _ = quad_req.step_1khz(now_us);
        }
        assert!(quad_req.mux().has_launched());
        assert!(-quad_req.physics().unwrap().state().pos_ned_m[2] > 1.5);

        // Stop CRSF after 1_500_000 us while keeping companion AutonomousVelocity streaming:
        let mut entered_descent = false;
        let mut touched_down_disarmed = false;
        for step in 1_501..=7_000_u64 {
            let now_us = step * 1_000;
            if step.is_multiple_of(20) {
                let hold = CompanionFrame::Command(CompanionCommand {
                    seq: step as u32,
                    mcu_session_nonce: 1,
                    producer_mcu_us: now_us,
                    source_age_us: 0,
                    mode: CompanionMode::HoldPosition,
                });
                quad_req.feed_companion_bytes(
                    now_us,
                    encode_companion_frame(&hold, &mut wire_buf).unwrap(),
                );
            }
            let (out, _) = quad_req.step_1khz(now_us);
            if step == 1_651 {
                assert!(out.armed);
                assert_eq!(
                    out.command,
                    MuxCommand::McuFailsafe(FailsafeAction::LevelDescent)
                );
                entered_descent = true;
            }
            if !quad_req.mux().is_armed() {
                assert_eq!(quad_req.physics().unwrap().state().pos_ned_m[2], 0.0);
                touched_down_disarmed = true;
                break;
            }
        }
        assert!(entered_descent && touched_down_disarmed);

        // 2. Quadcopter under RcPolicy::Optional: retains healthy CompanionAutonomous across RC loss,
        //    and Rover under RcPolicy::Required brakes to rest via SurfaceBrake before 2 s auto-disarm!
        let mut quad_opt = VirtualReflexNode::with_physics_and_rc_policy(
            VehicleDomain::Quadcopter,
            RcPolicy::Optional,
            SitlConfig::default(),
        );
        arm_node_cleanly(&mut quad_opt);
        for step in 10..=2_000_u64 {
            let now_us = step * 1_000;
            if step <= 600 && step.is_multiple_of(20) {
                quad_opt.feed_rc_bytes(
                    now_us,
                    &rc_with_stats(992, 992, 172, 992, true, false, &mut crsf_buf),
                );
            }
            if step.is_multiple_of(20) {
                let climb = CompanionFrame::Command(CompanionCommand {
                    seq: step as u32,
                    mcu_session_nonce: 1,
                    producer_mcu_us: now_us,
                    source_age_us: 0,
                    mode: CompanionMode::AutonomousVelocity {
                        vx_m_s: 0.0,
                        vy_m_s: 0.0,
                        vz_m_s: -1.5,
                        yaw_rate_rad_s: 0.0,
                    },
                });
                quad_opt.feed_companion_bytes(
                    now_us,
                    encode_companion_frame(&climb, &mut wire_buf).unwrap(),
                );
            }
            let (out, _) = quad_opt.step_1khz(now_us);
            assert!(out.armed);
            assert_eq!(out.authority(), ControlAuthority::CompanionAutonomous);
        }
        assert!(-quad_opt.physics().unwrap().state().pos_ned_m[2] > 1.5);

        let mut rover =
            VirtualReflexNode::with_physics(VehicleDomain::Rover, SitlConfig::default());
        arm_node_cleanly(&mut rover);
        for step in 10..=1_000_u64 {
            let now_us = step * 1_000;
            if step.is_multiple_of(20) {
                rover.feed_rc_bytes(
                    now_us,
                    &rc_with_stats(992, 992, 172, 992, true, false, &mut crsf_buf),
                );
                let drive = CompanionFrame::Command(CompanionCommand {
                    seq: step as u32,
                    mcu_session_nonce: 1,
                    producer_mcu_us: now_us,
                    source_age_us: 0,
                    mode: CompanionMode::AutonomousVelocity {
                        vx_m_s: 3.0,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                });
                rover.feed_companion_bytes(
                    now_us,
                    encode_companion_frame(&drive, &mut wire_buf).unwrap(),
                );
            }
            let _ = rover.step_1khz(now_us);
        }
        assert!(rover.physics().unwrap().state().vel_ned_m_s[0] > 1.5);
        for step in 1_001..=3_210_u64 {
            let now_us = step * 1_000;
            if step.is_multiple_of(20) {
                rover.feed_rc_bytes(
                    now_us,
                    &rc_with_stats(992, 992, 172, 992, true, false, &mut crsf_buf),
                );
            }
            let (out, _) = rover.step_1khz(now_us);
            if step == 1_201 {
                assert_eq!(
                    out.command,
                    MuxCommand::McuFailsafe(FailsafeAction::SurfaceBrake)
                );
            }
            if step == 3_202 {
                assert!(!out.armed);
            }
        }
        assert!(rover.physics().unwrap().state().vel_ned_m_s[0].abs() < 0.05);
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Seeded 1 kHz multi-fault reflex campaign
    // spec: openspec/specs/wire-link/spec.md#Requirement: Pure `#![no_std]` MCU wire trunk endpoint state machine
    #[test]
    fn replayed_companion_commands_never_refresh_heartbeat_and_expire_to_failsafe_at_201ms() {
        for domain in [
            VehicleDomain::Quadcopter,
            VehicleDomain::Rover,
            VehicleDomain::SurfaceBoat,
        ] {
            let mut node = VirtualReflexNode::with_physics(domain, SitlConfig::default());
            let mut crsf_buf = [0u8; CRSF_MAX_PACKET_LEN];
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            arm_node_cleanly(&mut node);

            // Accept fresh advancing `CompanionCommand(seq = 1)` at `10_000 us`.
            let fresh_auto = CompanionFrame::Command(CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 10_000,
                source_age_us: 0,
                mode: CompanionMode::AutonomousVelocity {
                    vx_m_s: 2.0,
                    vy_m_s: 0.0,
                    vz_m_s: if domain == VehicleDomain::Quadcopter {
                        -1.5
                    } else {
                        0.0
                    },
                    yaw_rate_rad_s: 0.0,
                },
            });
            node.feed_companion_bytes(
                10_000,
                encode_companion_frame(&fresh_auto, &mut wire_buf).unwrap(),
            );

            // Flood `50 Hz` (`every 20 ms`) duplicate (`seq = 1`, even with updated timestamps and
            // modes!) and out-of-order (`seq = 0`) commands with NO `Ping` or `Hello` traffic
            // through `300_000 us`. Replays MUST NOT refresh `note_companion_heartbeat` AND MUST
            // NOT trigger `SESSION_SEQ_RESET_US` (`> 200 ms` silence reset) to revive `seq = 1`.
            let mut first_failsafe_elapsed_us = None;
            for step in 0..=290_u64 {
                let now_us = 10_000 + step * 1_000;
                if step.is_multiple_of(20) {
                    node.feed_rc_bytes(
                        now_us,
                        &rc_with_stats(992, 992, 172, 992, true, false, &mut crsf_buf),
                    );
                }
                if step > 0 && step.is_multiple_of(20) {
                    let dup_cmd = CompanionFrame::Command(CompanionCommand {
                        seq: 1,
                        mcu_session_nonce: 1,
                        producer_mcu_us: now_us,
                        source_age_us: 0,
                        mode: CompanionMode::AutonomousVelocity {
                            vx_m_s: 4.0,
                            vy_m_s: 0.0,
                            vz_m_s: 0.0,
                            yaw_rate_rad_s: 0.0,
                        },
                    });
                    node.feed_companion_bytes(
                        now_us,
                        encode_companion_frame(&dup_cmd, &mut wire_buf).unwrap(),
                    );

                    let stale_cmd = CompanionFrame::Command(CompanionCommand {
                        seq: 0,
                        mcu_session_nonce: 1,
                        producer_mcu_us: now_us,
                        source_age_us: 0,
                        mode: CompanionMode::HoldPosition,
                    });
                    node.feed_companion_bytes(
                        now_us,
                        encode_companion_frame(&stale_cmd, &mut wire_buf).unwrap(),
                    );
                }

                let (out, safe) = node.step_1khz(now_us);
                let elapsed_us = now_us - 10_000;
                if elapsed_us <= 200_000 {
                    assert_eq!(out.authority(), ControlAuthority::CompanionAutonomous);
                } else {
                    assert_eq!(
                        out.authority(),
                        ControlAuthority::McuFailsafe,
                        "{domain:?} must remain in McuFailsafe at +{elapsed_us} us under continuous duplicate commands"
                    );
                    assert!(safe.is_zero_motion());
                    if first_failsafe_elapsed_us.is_none() {
                        first_failsafe_elapsed_us = Some(elapsed_us);
                    }
                }
            }

            assert_eq!(
                first_failsafe_elapsed_us,
                Some(201_000),
                "{domain:?} must engage McuFailsafe at exact 201_000 us when only duplicate/stale commands arrive"
            );
            assert_eq!(node.replayed_commands(), 28);
            assert_eq!(node.rx_wire_ok(), 2);
            assert_eq!(node.crc_error_count(), 0);

            // A genuinely advancing `seq = 2` command at `310_000 us` recovers companion authority cleanly.
            let recovery_cmd = CompanionFrame::Command(CompanionCommand {
                seq: 2,
                mcu_session_nonce: 1,
                producer_mcu_us: 310_000,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            });
            node.feed_companion_bytes(
                310_000,
                encode_companion_frame(&recovery_cmd, &mut wire_buf).unwrap(),
            );
            node.feed_rc_bytes(
                310_000,
                &rc_with_stats(992, 992, 172, 992, true, false, &mut crsf_buf),
            );
            let (out_rec, _) = node.step_1khz(310_000);
            assert_eq!(out_rec.authority(), ControlAuthority::CompanionAutonomous);
            assert_eq!(node.rx_wire_ok(), 3);
        }
    }

    // spec: openspec/specs/fault-soak/spec.md#Requirement: Seeded 1 kHz multi-fault reflex campaign
    // spec: openspec/specs/crsf-mux/spec.md#Requirement: Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[test]
    fn dead_producer_with_live_40hz_pings_and_1hz_hellos_enters_mcu_failsafe_at_exact_201ms() {
        for domain in [
            VehicleDomain::Quadcopter,
            VehicleDomain::Rover,
            VehicleDomain::SurfaceBoat,
        ] {
            for (mode, expected_auth) in [
                (
                    CompanionMode::AutonomousVelocity {
                        vx_m_s: 2.0,
                        vy_m_s: 0.0,
                        vz_m_s: if domain == VehicleDomain::Quadcopter {
                            -1.5
                        } else {
                            0.0
                        },
                        yaw_rate_rad_s: 0.0,
                    },
                    ControlAuthority::CompanionAutonomous,
                ),
                (
                    CompanionMode::HoldPosition,
                    ControlAuthority::CompanionAutonomous,
                ),
                (
                    CompanionMode::TeleopVelocity {
                        vx_m_s: 1.5,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.1,
                    },
                    ControlAuthority::CompanionTeleop,
                ),
            ] {
                let mut node = VirtualReflexNode::with_physics(domain, SitlConfig::default());
                let mut crsf_buf = [0u8; CRSF_MAX_PACKET_LEN];
                let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
                arm_node_cleanly(&mut node);

                // Producer delivers one valid `CompanionCommand(seq = 1)` at `10_000 us` and then
                // dies while `bbnav::trunk` continues sending `40 Hz` `Ping`s + `1 Hz` `Hello`s!
                let cmd_frame = CompanionFrame::Command(CompanionCommand {
                    seq: 1,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 10_000,
                    source_age_us: 0,
                    mode,
                });
                node.feed_companion_bytes(
                    10_000,
                    encode_companion_frame(&cmd_frame, &mut wire_buf).unwrap(),
                );

                let mut ping_seq = 0u32;
                let mut first_failsafe_elapsed_us = None;
                for step in 0..=250_u64 {
                    let now_us = 10_000 + step * 1_000;
                    if step.is_multiple_of(20) {
                        node.feed_rc_bytes(
                            now_us,
                            &rc_with_stats(992, 992, 172, 992, true, false, &mut crsf_buf),
                        );
                    }
                    if step.is_multiple_of(25) {
                        ping_seq = ping_seq.wrapping_add(1);
                        let ping = CompanionFrame::Ping(PingFrame {
                            ping_seq,
                            t1_companion_tx_us: now_us,
                        });
                        node.feed_companion_bytes(
                            now_us,
                            encode_companion_frame(&ping, &mut wire_buf).unwrap(),
                        );
                    }
                    if step == 0 || step == 100 || step == 200 {
                        let hello = CompanionFrame::Hello(HelloFrame::current(0xABCD_1234));
                        node.feed_companion_bytes(
                            now_us,
                            encode_companion_frame(&hello, &mut wire_buf).unwrap(),
                        );
                    }

                    let (out, safe) = node.step_1khz(now_us);
                    let elapsed_us = now_us - 10_000;
                    if elapsed_us <= COMPANION_TIMEOUT_US {
                        assert_eq!(
                            out.authority(),
                            expected_auth,
                            "{domain:?} {mode:?} must retain {expected_auth:?} at +{elapsed_us} us"
                        );
                    } else {
                        assert_eq!(
                            out.authority(),
                            ControlAuthority::McuFailsafe,
                            "{domain:?} {mode:?} must reach McuFailsafe at +{elapsed_us} us despite 40 Hz Pings"
                        );
                        assert!(safe.is_zero_motion());
                        if first_failsafe_elapsed_us.is_none() {
                            first_failsafe_elapsed_us = Some(elapsed_us);
                        }
                    }
                }

                assert_eq!(
                    first_failsafe_elapsed_us,
                    Some(201_000),
                    "{domain:?} {mode:?} must enter McuFailsafe at exact 201_000 us"
                );
            }
        }
    }

    // spec: crsf-mux / Shared 4-step network-arm tick ordering in `bbcore::reflex::step_inputs`
    // spec: crsf-mux / MCU-side IMU stationary proxy for network arming
    #[test]
    fn virtual_reflex_node_end_to_end_network_arm_preconditions_restart_and_already_armed_in_flight()
     {
        use bbcore::{DomainMixOutput, mix_safe_envelope};
        use bbwire::ArmRequestFrame;

        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut crsf_buf = [0u8; CRSF_MAX_PACKET_LEN];

        // 1. Absent IMU (physics-less node) always fails closed with VehicleNotStationary.
        let mut no_imu =
            VirtualReflexNode::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
        let mut tx = Vec::new();
        no_imu.feed_companion_bytes(
            10_000,
            encode_companion_frame(
                &CompanionFrame::Ping(PingFrame {
                    ping_seq: 1,
                    t1_companion_tx_us: 10_000,
                }),
                &mut wire_buf,
            )
            .unwrap(),
        );
        no_imu.poll_companion_tx(10_050, &mut tx);
        let nonce = no_imu.wire_trunk().session_nonce();
        for (seq, t, mode) in [
            (1, 11_000, CompanionMode::Disarmed),
            (2, 12_000, CompanionMode::HoldPosition),
        ] {
            no_imu.feed_companion_bytes(
                t,
                encode_companion_frame(
                    &CompanionFrame::Command(CompanionCommand {
                        seq,
                        mcu_session_nonce: nonce,
                        producer_mcu_us: t,
                        source_age_us: 0,
                        mode,
                    }),
                    &mut wire_buf,
                )
                .unwrap(),
            );
            let _ = no_imu.step_1khz(t);
        }
        for step in 1..=600u64 {
            let _ = no_imu.step_1khz(12_000 + step * 1_000);
        }
        assert!(!no_imu.is_stationary(612_000));
        no_imu.feed_companion_bytes(
            613_000,
            encode_companion_frame(
                &CompanionFrame::Command(CompanionCommand {
                    seq: 3,
                    mcu_session_nonce: nonce,
                    producer_mcu_us: 613_000,
                    source_age_us: 0,
                    mode: CompanionMode::HoldPosition,
                }),
                &mut wire_buf,
            )
            .unwrap(),
        );
        no_imu.feed_companion_bytes(
            613_000,
            encode_companion_frame(
                &CompanionFrame::ArmRequest(ArmRequestFrame {
                    seq: 1,
                    mcu_session_nonce: nonce,
                    timestamp_us: 613_000,
                    sync_ping_seq: 1,
                    sync_t3_mcu_us: 10_050,
                }),
                &mut wire_buf,
            )
            .unwrap(),
        );
        let (out, _) = no_imu.step_1khz(613_000);
        assert_eq!(
            no_imu.last_arm_outcome(),
            Some(Err(NetworkArmReject::VehicleNotStationary))
        );
        assert!(!out.armed);

        // 2. RcPolicy::Required and legged domains fail closed.
        let mut req_node =
            VirtualReflexNode::with_physics(VehicleDomain::Quadcopter, SitlConfig::default());
        let req_nonce = req_node.wire_trunk().session_nonce();
        req_node.feed_companion_bytes(
            10_000,
            encode_companion_frame(
                &CompanionFrame::ArmRequest(ArmRequestFrame {
                    seq: 1,
                    mcu_session_nonce: req_nonce,
                    timestamp_us: 10_000,
                    sync_ping_seq: 1,
                    sync_t3_mcu_us: 10_000,
                }),
                &mut wire_buf,
            )
            .unwrap(),
        );
        let (out, _) = req_node.step_1khz(10_000);
        assert_eq!(
            req_node.last_arm_outcome(),
            Some(Err(NetworkArmReject::RcPolicyRequired))
        );
        assert!(!out.armed);

        for legged in [VehicleDomain::Biped, VehicleDomain::Quadruped] {
            let mut lnode = VirtualReflexNode::with_rc_policy(legged, RcPolicy::Optional);
            let lnonce = lnode.wire_trunk().session_nonce();
            // Without Pong clock lock or companion heartbeat, legged network arm fails closed.
            lnode.feed_companion_bytes(
                10_000,
                encode_companion_frame(
                    &CompanionFrame::ArmRequest(ArmRequestFrame {
                        seq: 1,
                        mcu_session_nonce: lnonce,
                        timestamp_us: 10_000,
                        sync_ping_seq: 1,
                        sync_t3_mcu_us: 10_000,
                    }),
                    &mut wire_buf,
                )
                .unwrap(),
            );
            let (out, _) = lnode.step_1khz(10_000);
            assert_eq!(
                lnode.last_arm_outcome(),
                Some(Err(NetworkArmReject::CompanionUnhealthyOrUnlocked))
            );
            assert!(!out.armed);
        }

        // 3. Full physics-backed RcPolicy::Optional Rover: dwell, preconditions, arming,
        //    replay, and AlreadyArmed in motion leaving propulsion uncut.
        let mut node = VirtualReflexNode::with_physics_and_rc_policy(
            VehicleDomain::Rover,
            RcPolicy::Optional,
            SitlConfig::default(),
        );
        let n = node.wire_trunk().session_nonce();
        let mut cmd_seq = 0u32;
        let send_cmd = |node: &mut VirtualReflexNode,
                        t: u64,
                        seq: &mut u32,
                        mode: CompanionMode,
                        buf: &mut [u8; MAX_WIRE_FRAME_LEN]| {
            *seq += 1;
            node.feed_companion_bytes(
                t,
                encode_companion_frame(
                    &CompanionFrame::Command(CompanionCommand {
                        seq: *seq,
                        mcu_session_nonce: n,
                        producer_mcu_us: t,
                        source_age_us: 0,
                        mode,
                    }),
                    buf,
                )
                .unwrap(),
            );
        };

        // Ping/Pong at t = 10_000 -> t3 = 10_050.
        node.feed_companion_bytes(
            10_000,
            encode_companion_frame(
                &CompanionFrame::Ping(PingFrame {
                    ping_seq: 5,
                    t1_companion_tx_us: 10_000,
                }),
                &mut wire_buf,
            )
            .unwrap(),
        );
        tx.clear();
        node.poll_companion_tx(10_050, &mut tx);

        // Before 500 ms dwell (step 0..499): still not stationary.
        send_cmd(
            &mut node,
            10_000,
            &mut cmd_seq,
            CompanionMode::Disarmed,
            &mut wire_buf,
        );
        let _ = node.step_1khz(10_000);
        for ms in 1..500u64 {
            let t = 10_000 + ms * 1_000;
            if ms % 50 == 0 {
                send_cmd(
                    &mut node,
                    t,
                    &mut cmd_seq,
                    CompanionMode::HoldPosition,
                    &mut wire_buf,
                );
            }
            let _ = node.step_1khz(t);
        }
        assert!(!node.is_stationary(509_000));

        // Step 500 -> t = 510_000: 500 ms continuous quiet IMU achieved!
        send_cmd(
            &mut node,
            510_000,
            &mut cmd_seq,
            CompanionMode::HoldPosition,
            &mut wire_buf,
        );
        let _ = node.step_1khz(510_000);
        assert!(node.is_stationary(510_000));

        // Wrong boot nonce dropped silently.
        node.feed_companion_bytes(
            511_000,
            encode_companion_frame(
                &CompanionFrame::ArmRequest(ArmRequestFrame {
                    seq: 1,
                    mcu_session_nonce: n ^ 0xFF,
                    timestamp_us: 511_000,
                    sync_ping_seq: 5,
                    sync_t3_mcu_us: 10_050,
                }),
                &mut wire_buf,
            )
            .unwrap(),
        );
        let (out, _) = node.step_1khz(511_000);
        assert_eq!(node.last_arm_outcome(), None);
        assert!(!out.armed);

        // Unmatched Pong echo -> CompanionUnhealthyOrUnlocked.
        node.feed_companion_bytes(
            512_000,
            encode_companion_frame(
                &CompanionFrame::ArmRequest(ArmRequestFrame {
                    seq: 1,
                    mcu_session_nonce: n,
                    timestamp_us: 512_000,
                    sync_ping_seq: 99,
                    sync_t3_mcu_us: 10_050,
                }),
                &mut wire_buf,
            )
            .unwrap(),
        );
        let (out, _) = node.step_1khz(512_000);
        assert_eq!(
            node.take_last_arm_outcome(),
            Some(Err(NetworkArmReject::CompanionUnhealthyOrUnlocked))
        );
        assert!(!out.armed);

        // #88 future timestamp (+2_001 us) -> ReplayOrStaleRequest.
        node.feed_companion_bytes(
            513_000,
            encode_companion_frame(
                &CompanionFrame::ArmRequest(ArmRequestFrame {
                    seq: 2,
                    mcu_session_nonce: n,
                    timestamp_us: 515_001,
                    sync_ping_seq: 5,
                    sync_t3_mcu_us: 10_050,
                }),
                &mut wire_buf,
            )
            .unwrap(),
        );
        let (out, _) = node.step_1khz(513_000);
        assert_eq!(
            node.take_last_arm_outcome(),
            Some(Err(NetworkArmReject::ReplayOrStaleRequest))
        );
        assert!(!out.armed);

        // Fresh RC arm-low veto blocks arming.
        node.feed_rc_bytes(
            514_000,
            &rc_with_stats(992, 992, 172, 992, false, false, &mut crsf_buf),
        );
        node.feed_companion_bytes(
            514_000,
            encode_companion_frame(
                &CompanionFrame::ArmRequest(ArmRequestFrame {
                    seq: 3,
                    mcu_session_nonce: n,
                    timestamp_us: 514_000,
                    sync_ping_seq: 5,
                    sync_t3_mcu_us: 10_050,
                }),
                &mut wire_buf,
            )
            .unwrap(),
        );
        let (out, _) = node.step_1khz(514_000);
        assert_eq!(
            node.take_last_arm_outcome(),
            Some(Err(NetworkArmReject::RcSwitchVeto))
        );
        assert!(!out.armed);

        // Let RC expire (> 150 ms) while keeping HoldPosition fresh. Because the fresh RC arm-low
        // veto cleared `seen_companion_disarm`, send a fresh `Disarmed` command followed by
        // `HoldPosition` before the valid ArmRequest!
        for ms in 1..=160u64 {
            let t = 514_000 + ms * 1_000;
            if ms == 155 {
                send_cmd(
                    &mut node,
                    t,
                    &mut cmd_seq,
                    CompanionMode::Disarmed,
                    &mut wire_buf,
                );
            } else if ms % 50 == 0 {
                send_cmd(
                    &mut node,
                    t,
                    &mut cmd_seq,
                    CompanionMode::HoldPosition,
                    &mut wire_buf,
                );
            }
            let _ = node.step_1khz(t);
        }
        let arm_t = 675_000u64;
        send_cmd(
            &mut node,
            arm_t,
            &mut cmd_seq,
            CompanionMode::HoldPosition,
            &mut wire_buf,
        );
        let valid_arm_wire = encode_companion_frame(
            &CompanionFrame::ArmRequest(ArmRequestFrame {
                seq: 4,
                mcu_session_nonce: n,
                timestamp_us: arm_t,
                sync_ping_seq: 5,
                sync_t3_mcu_us: 10_050,
            }),
            &mut wire_buf,
        )
        .unwrap()
        .to_vec();
        node.feed_companion_bytes(arm_t, &valid_arm_wire);
        let (armed_out, armed_env) = node.step_1khz(arm_t);
        assert_eq!(node.take_last_arm_outcome(), Some(Ok(())));
        assert!(armed_out.armed && !armed_out.has_launched);
        assert_eq!(
            mix_safe_envelope(
                VehicleDomain::Rover,
                &armed_env,
                bbcore::BodyFeedback::level_at_rest()
            ),
            DomainMixOutput::armed_idle()
        );

        // Replaying the exact same frame is dropped at endpoint without disturbing armed state.
        node.feed_companion_bytes(arm_t + 1_000, &valid_arm_wire);
        let (after_dup, _) = node.step_1khz(arm_t + 1_000);
        assert_eq!(node.replayed_arm_requests(), 1);
        assert_eq!(node.last_arm_outcome(), None);
        assert!(after_dup.armed);

        // Launch rover into motion and confirm AlreadyArmed in motion NEVER cuts propulsion!
        for ms in 2..=600u64 {
            let t = arm_t + ms * 1_000;
            if ms % 20 == 0 {
                send_cmd(
                    &mut node,
                    t,
                    &mut cmd_seq,
                    CompanionMode::AutonomousVelocity {
                        vx_m_s: 2.0,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                    &mut wire_buf,
                );
            }
            let _ = node.step_1khz(t);
        }
        let motion_t = arm_t + 601_000;
        send_cmd(
            &mut node,
            motion_t,
            &mut cmd_seq,
            CompanionMode::AutonomousVelocity {
                vx_m_s: 2.0,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
            &mut wire_buf,
        );
        node.feed_companion_bytes(
            motion_t,
            encode_companion_frame(
                &CompanionFrame::ArmRequest(ArmRequestFrame {
                    seq: 5,
                    mcu_session_nonce: n,
                    timestamp_us: motion_t,
                    sync_ping_seq: 5,
                    sync_t3_mcu_us: 10_050,
                }),
                &mut wire_buf,
            )
            .unwrap(),
        );
        let (in_motion_out, in_motion_env) = node.step_1khz(motion_t);
        assert_eq!(
            node.take_last_arm_outcome(),
            Some(Err(NetworkArmReject::AlreadyArmed))
        );
        assert!(in_motion_out.armed && in_motion_out.has_launched);
        let mix_out = mix_safe_envelope(
            VehicleDomain::Rover,
            &in_motion_env,
            bbcore::BodyFeedback::level_at_rest(),
        );
        assert!(mix_out.armed && mix_out.wrench.throttle_or_surge_norm > 0.5);
    }

    // spec: dxl-bus / `#![no_std]` `JointBus` trait and single-table `LeggedPostureSupervisor` (`crates/bbcore/src/legged.rs`)
    // spec: crsf-mux / Legged `CommandMux` arming, `CrouchSafe` failsafe, single `10 s` idle disarm, and rigid-domain rejection
    #[test]
    fn virtual_reflex_node_legged_post_mux_supervisor_disarms_on_blackout_disarm_rc_loss_idle_fault_and_effective_idle()
     {
        use bbcore::{JointOutputMode, LeggedPosturePhase};
        use bbwire::{CompanionFrame, CompanionMode, LeggedJointTargets, encode_companion_frame};

        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut rc_buf = [0u8; CRSF_MAX_PACKET_LEN];

        let feed_rc = |node: &mut VirtualReflexNode,
                       t_us: u64,
                       arm_high: bool,
                       override_high: bool,
                       aux_stand: bool,
                       roll_ticks: u16,
                       rc_buf: &mut [u8; CRSF_MAX_PACKET_LEN]| {
            let mut ch = [CRSF_TICKS_MID; CRSF_NUM_CHANNELS];
            ch[0] = roll_ticks;
            ch[2] = bbcrsf::CRSF_TICKS_MIN;
            ch[4] = if arm_high {
                bbcrsf::CRSF_TICKS_MAX
            } else {
                bbcrsf::CRSF_TICKS_MIN
            };
            ch[5] = if override_high {
                bbcrsf::CRSF_TICKS_MAX
            } else {
                bbcrsf::CRSF_TICKS_MIN
            };
            ch[6] = if aux_stand {
                bbcrsf::CRSF_TICKS_MAX
            } else {
                bbcrsf::CRSF_TICKS_MIN
            };
            let ls = bbcrsf::encode_link_statistics(
                &bbcrsf::LinkStatistics {
                    uplink_rssi_ant1: 50,
                    uplink_rssi_ant2: 50,
                    uplink_link_quality: 100,
                    uplink_snr_db: 10,
                    active_antenna: 0,
                    rf_mode: 2,
                    uplink_tx_power: 1,
                    downlink_rssi: 50,
                    downlink_link_quality: 100,
                    downlink_snr_db: 10,
                },
                rc_buf,
            )
            .unwrap();
            node.feed_rc_bytes(t_us, ls);
            let f = encode_rc_channels(&ch, rc_buf).unwrap();
            node.feed_rc_bytes(t_us, f);
        };

        let send_cmd = |node: &mut VirtualReflexNode,
                        t_us: u64,
                        seq: &mut u32,
                        mode: CompanionMode,
                        wire_buf: &mut [u8; MAX_WIRE_FRAME_LEN]| {
            let s = *seq;
            *seq += 1;
            let nonce = node.wire_trunk().session_nonce();
            let f = encode_companion_frame(
                &CompanionFrame::Command(CompanionCommand {
                    seq: s,
                    mcu_session_nonce: nonce,
                    producer_mcu_us: t_us,
                    source_age_us: 0,
                    mode,
                }),
                wire_buf,
            )
            .unwrap();
            node.feed_companion_bytes(t_us, f);
        };

        let active_target = |mask: u16| {
            let mut pos = [0.0f32; bbwire::MAX_JOINTS];
            pos[0] = 0.25;
            LeggedJointTargets::from_physical(
                mask,
                &pos,
                &[0.0; bbwire::MAX_JOINTS],
                &[0.0; bbwire::MAX_JOINTS],
                &[1.0; bbwire::MAX_JOINTS],
                &[0.5; bbwire::MAX_JOINTS],
            )
            .unwrap()
        };

        // 1. Both Biped and Quadruped (RcPolicy::Optional): arm via neutral RC at 2 ms, command one
        //    joint at 3 ms, black out -> CrouchSafe at 204 ms, finishes 700 ms crouch at 904 ms
        //    disarming BOTH mux_out and mux BEFORE returning; recovered targets before 700 ms (500 ms)
        //    do NOT preempt crouch and fresh targets after 700 ms (906 ms) do NOT re-arm!
        for domain in [VehicleDomain::Biped, VehicleDomain::Quadruped] {
            let mut node = VirtualReflexNode::with_rc_policy(domain, RcPolicy::Optional);

            let mut seq = 1u32;
            send_cmd(
                &mut node,
                1_000,
                &mut seq,
                CompanionMode::HoldPosition,
                &mut wire_buf,
            );
            feed_rc(
                &mut node,
                1_000,
                false,
                false,
                false,
                CRSF_TICKS_MID,
                &mut rc_buf,
            );
            let _ = node.step_1khz(1_000);

            send_cmd(
                &mut node,
                2_000,
                &mut seq,
                CompanionMode::HoldPosition,
                &mut wire_buf,
            );
            feed_rc(
                &mut node,
                2_000,
                true,
                false,
                false,
                CRSF_TICKS_MID,
                &mut rc_buf,
            );
            let (armed_out, _) = node.step_1khz(2_000);
            assert!(armed_out.armed);

            // Command joint 0 at 3 ms -> CompanionActive.
            send_cmd(
                &mut node,
                3_000,
                &mut seq,
                CompanionMode::LeggedJointTargets(active_target(0x0001)),
                &mut wire_buf,
            );
            let (walk_out, _) = node.step_1khz(3_000);
            assert!(walk_out.armed);
            assert_eq!(
                node.last_legged_output().unwrap().phase,
                LeggedPosturePhase::CompanionActive
            );

            // Step every ms through blackout at 204 ms -> CrouchSafe starts at 204 ms.
            for ms in 4..=204u64 {
                let (out, _) = node.step_1khz(ms * 1_000);
                if ms == 204 {
                    assert!(out.armed);
                    assert_eq!(
                        node.last_legged_output().unwrap().phase,
                        LeggedPosturePhase::Crouching {
                            start_us: 204_000,
                            lock_until_disarm: true
                        }
                    );
                }
            }

            // Recovering companion targets mid-crouch (500 ms) MUST NOT preempt crouch.
            for ms in 205..=903u64 {
                let t = ms * 1_000;
                if ms == 500 || ms == 600 || ms == 700 || ms == 800 {
                    send_cmd(
                        &mut node,
                        t,
                        &mut seq,
                        CompanionMode::LeggedJointTargets(active_target(0x0001)),
                        &mut wire_buf,
                    );
                }
                let (out, _) = node.step_1khz(t);
                assert!(out.armed);
                assert!(matches!(
                    node.last_legged_output().unwrap().phase,
                    LeggedPosturePhase::Crouching {
                        start_us: 204_000,
                        lock_until_disarm: true
                    }
                ));
            }

            // At 904 ms (204 ms + 700 ms): crouch finishes -> TorqueOff + mux disarmed BEFORE return!
            let (done_out, _) = node.step_1khz(904_000);
            assert!(
                !done_out.armed,
                "domain={domain:?} must report disarmed at 904 ms"
            );
            assert!(!node.mux().is_armed());
            assert_eq!(
                node.last_legged_output().unwrap().command.mode,
                JointOutputMode::TorqueOff
            );

            // Fresh companion targets at 906 ms MUST NOT regain armed companion authority!
            send_cmd(
                &mut node,
                906_000,
                &mut seq,
                CompanionMode::LeggedJointTargets(active_target(0x0001)),
                &mut wire_buf,
            );
            let (after_out, _) = node.step_1khz(906_000);
            assert!(
                !after_out.armed,
                "domain={domain:?} must stay disarmed at 906 ms"
            );
            assert!(!node.mux().is_armed());
            assert_eq!(
                node.last_legged_output().unwrap().command.mode,
                JointOutputMode::TorqueOff
            );
        }

        // 2. Explicit companion Disarmed while walking -> 700 ms crouch -> disarms mux cleanly.
        {
            let mut node =
                VirtualReflexNode::with_rc_policy(VehicleDomain::Biped, RcPolicy::Optional);
            let mut seq = 1u32;
            send_cmd(
                &mut node,
                1_000,
                &mut seq,
                CompanionMode::HoldPosition,
                &mut wire_buf,
            );
            feed_rc(
                &mut node,
                1_000,
                false,
                false,
                false,
                CRSF_TICKS_MID,
                &mut rc_buf,
            );
            let _ = node.step_1khz(1_000);
            send_cmd(
                &mut node,
                2_000,
                &mut seq,
                CompanionMode::HoldPosition,
                &mut wire_buf,
            );
            feed_rc(
                &mut node,
                2_000,
                true,
                false,
                false,
                CRSF_TICKS_MID,
                &mut rc_buf,
            );
            let _ = node.step_1khz(2_000);
            send_cmd(
                &mut node,
                3_000,
                &mut seq,
                CompanionMode::LeggedJointTargets(active_target(0x0001)),
                &mut wire_buf,
            );
            let _ = node.step_1khz(3_000);
            send_cmd(
                &mut node,
                10_000,
                &mut seq,
                CompanionMode::Disarmed,
                &mut wire_buf,
            );
            let (c0, _) = node.step_1khz(10_000);
            assert!(c0.armed);
            assert!(matches!(
                node.last_legged_output().unwrap().phase,
                LeggedPosturePhase::Crouching {
                    start_us: 10_000,
                    lock_until_disarm: true
                }
            ));
            let (done, _) = node.step_1khz(710_000);
            assert!(!done.armed && !node.mux().is_armed());
        }

        // 3. Required-RC loss while walking -> 700 ms crouch -> disarms mux cleanly.
        {
            let mut node =
                VirtualReflexNode::with_rc_policy(VehicleDomain::Quadruped, RcPolicy::Required);
            let mut seq = 1u32;
            send_cmd(
                &mut node,
                1_000,
                &mut seq,
                CompanionMode::HoldPosition,
                &mut wire_buf,
            );
            feed_rc(
                &mut node,
                1_000,
                false,
                false,
                false,
                CRSF_TICKS_MID,
                &mut rc_buf,
            );
            let _ = node.step_1khz(1_000);
            send_cmd(
                &mut node,
                2_000,
                &mut seq,
                CompanionMode::HoldPosition,
                &mut wire_buf,
            );
            feed_rc(
                &mut node,
                2_000,
                true,
                false,
                false,
                CRSF_TICKS_MID,
                &mut rc_buf,
            );
            let _ = node.step_1khz(2_000);
            send_cmd(
                &mut node,
                3_000,
                &mut seq,
                CompanionMode::LeggedJointTargets(active_target(0x0001)),
                &mut wire_buf,
            );
            let _ = node.step_1khz(3_000);
            // Stop RC at 2 ms while keeping companion fresh -> RC expires at 152_001 us -> CrouchSafe.
            send_cmd(
                &mut node,
                160_000,
                &mut seq,
                CompanionMode::LeggedJointTargets(active_target(0x0001)),
                &mut wire_buf,
            );
            let (rc_lost, _) = node.step_1khz(160_000);
            assert!(rc_lost.armed);
            assert!(matches!(
                node.last_legged_output().unwrap().phase,
                LeggedPosturePhase::Crouching {
                    start_us: 160_000,
                    lock_until_disarm: true
                }
            ));
            let (done, _) = node.step_1khz(860_000);
            assert!(!done.armed && !node.mux().is_armed());
        }

        // 4. Idle fault (companion blackout while ArmedIdle) disarms IMMEDIATELY on the fault tick!
        {
            let mut node =
                VirtualReflexNode::with_rc_policy(VehicleDomain::Biped, RcPolicy::Optional);
            let mut seq = 1u32;
            send_cmd(
                &mut node,
                1_000,
                &mut seq,
                CompanionMode::HoldPosition,
                &mut wire_buf,
            );
            feed_rc(
                &mut node,
                1_000,
                false,
                false,
                false,
                CRSF_TICKS_MID,
                &mut rc_buf,
            );
            let _ = node.step_1khz(1_000);
            send_cmd(
                &mut node,
                2_000,
                &mut seq,
                CompanionMode::HoldPosition,
                &mut wire_buf,
            );
            feed_rc(
                &mut node,
                2_000,
                true,
                false,
                false,
                CRSF_TICKS_MID,
                &mut rc_buf,
            );
            let (armed, _) = node.step_1khz(2_000);
            assert!(armed.armed);
            assert_eq!(
                node.last_legged_output().unwrap().phase,
                LeggedPosturePhase::ArmedIdle
            );
            // Companion expires at 202_001 us -> immediate disarm on the exact fault tick!
            let (idle_fault, _) = node.step_1khz(202_001);
            assert!(!idle_fault.armed && !node.mux().is_armed());
            assert_eq!(
                node.last_legged_output().unwrap().command.mode,
                JointOutputMode::TorqueOff
            );
        }

        // 5. Effective idle timeout in VirtualReflexNode for denied P1 stand (roll deflected)
        //    and masked-out P3 active_mask (0x8000 vs 0x0FFF) -> disarms at 10_000_001 us!
        for use_denied_p1 in [true, false] {
            let mut node =
                VirtualReflexNode::with_rc_policy(VehicleDomain::Quadruped, RcPolicy::Required);
            let mut seq = 1u32;
            send_cmd(
                &mut node,
                1_000,
                &mut seq,
                CompanionMode::HoldPosition,
                &mut wire_buf,
            );
            feed_rc(
                &mut node,
                1_000,
                false,
                false,
                false,
                CRSF_TICKS_MID,
                &mut rc_buf,
            );
            let _ = node.step_1khz(1_000);
            send_cmd(
                &mut node,
                2_000,
                &mut seq,
                CompanionMode::HoldPosition,
                &mut wire_buf,
            );
            feed_rc(
                &mut node,
                2_000,
                true,
                false,
                false,
                CRSF_TICKS_MID,
                &mut rc_buf,
            );
            let (armed, _) = node.step_1khz(2_000);
            assert!(armed.armed);

            let mut t = 52_000u64;
            while t <= 10_002_000 {
                if use_denied_p1 {
                    feed_rc(
                        &mut node,
                        t,
                        true,
                        true,
                        true,
                        bbcrsf::CRSF_TICKS_MAX,
                        &mut rc_buf,
                    );
                } else {
                    feed_rc(
                        &mut node,
                        t,
                        true,
                        false,
                        false,
                        CRSF_TICKS_MID,
                        &mut rc_buf,
                    );
                    send_cmd(
                        &mut node,
                        t,
                        &mut seq,
                        CompanionMode::LeggedJointTargets(active_target(0x8000)),
                        &mut wire_buf,
                    );
                }
                let (s, _) = node.step_1khz(t);
                assert!(s.armed, "use_denied_p1={use_denied_p1} t={t}");
                assert_eq!(
                    node.last_legged_output().unwrap().phase,
                    LeggedPosturePhase::ArmedIdle
                );
                t += 50_000;
            }

            let t_over = 10_002_001u64;
            if use_denied_p1 {
                feed_rc(
                    &mut node,
                    t_over,
                    true,
                    true,
                    true,
                    bbcrsf::CRSF_TICKS_MAX,
                    &mut rc_buf,
                );
            } else {
                feed_rc(
                    &mut node,
                    t_over,
                    true,
                    false,
                    false,
                    CRSF_TICKS_MID,
                    &mut rc_buf,
                );
                send_cmd(
                    &mut node,
                    t_over,
                    &mut seq,
                    CompanionMode::LeggedJointTargets(active_target(0x8000)),
                    &mut wire_buf,
                );
            }
            let (over, _) = node.step_1khz(t_over);
            assert!(!over.armed && !node.mux().is_armed());
        }
    }

    // spec: dxl-bus / `#![no_std]` `JointBus` trait and single-table `LeggedPostureSupervisor` (`crates/bbcore/src/legged.rs`)
    // spec: crsf-mux / Shared 4-step network-arm tick ordering in `bbcore::reflex::step_inputs`
    #[test]
    fn virtual_reflex_node_batched_crsf_arm_low_forces_t0_and_domain_reconfig_fails_closed() {
        use bbcore::{JointOutputMode, LeggedPosturePhase};
        use bbwire::{CompanionFrame, CompanionMode, LeggedJointTargets, encode_companion_frame};

        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut rc_buf = [0u8; CRSF_MAX_PACKET_LEN];

        let encode_rc_frame =
            |arm_high: bool,
             override_high: bool,
             aux_stand: bool,
             roll_ticks: u16,
             rc_buf: &mut [u8; CRSF_MAX_PACKET_LEN]| {
                let mut ch = [CRSF_TICKS_MID; CRSF_NUM_CHANNELS];
                ch[0] = roll_ticks;
                ch[2] = bbcrsf::CRSF_TICKS_MIN;
                ch[4] = if arm_high {
                    bbcrsf::CRSF_TICKS_MAX
                } else {
                    bbcrsf::CRSF_TICKS_MIN
                };
                ch[5] = if override_high {
                    bbcrsf::CRSF_TICKS_MAX
                } else {
                    bbcrsf::CRSF_TICKS_MIN
                };
                ch[6] = if aux_stand {
                    bbcrsf::CRSF_TICKS_MAX
                } else {
                    bbcrsf::CRSF_TICKS_MIN
                };
                encode_rc_channels(&ch, rc_buf).unwrap().to_vec()
            };

        let feed_stats =
            |node: &mut VirtualReflexNode, t_us: u64, rc_buf: &mut [u8; CRSF_MAX_PACKET_LEN]| {
                let ls = bbcrsf::encode_link_statistics(
                    &bbcrsf::LinkStatistics {
                        uplink_rssi_ant1: 50,
                        uplink_rssi_ant2: 50,
                        uplink_link_quality: 100,
                        uplink_snr_db: 10,
                        active_antenna: 0,
                        rf_mode: 2,
                        uplink_tx_power: 1,
                        downlink_rssi: 50,
                        downlink_link_quality: 100,
                        downlink_snr_db: 10,
                    },
                    rc_buf,
                )
                .unwrap();
                node.feed_rc_bytes(t_us, ls);
            };

        let send_cmd = |node: &mut VirtualReflexNode,
                        t_us: u64,
                        seq: &mut u32,
                        mode: CompanionMode,
                        wire_buf: &mut [u8; MAX_WIRE_FRAME_LEN]| {
            let s = *seq;
            *seq += 1;
            let nonce = node.wire_trunk().session_nonce();
            let f = encode_companion_frame(
                &CompanionFrame::Command(CompanionCommand {
                    seq: s,
                    mcu_session_nonce: nonce,
                    producer_mcu_us: t_us,
                    source_age_us: 0,
                    mode,
                }),
                wire_buf,
            )
            .unwrap();
            node.feed_companion_bytes(t_us, f);
        };

        let active_target = |mask: u16| {
            let mut pos = [0.0f32; bbwire::MAX_JOINTS];
            pos[0] = 0.25;
            LeggedJointTargets::from_physical(
                mask,
                &pos,
                &[0.0; bbwire::MAX_JOINTS],
                &[0.0; bbwire::MAX_JOINTS],
                &[1.0; bbwire::MAX_JOINTS],
                &[0.5; bbwire::MAX_JOINTS],
            )
            .unwrap()
        };

        // 1. Real encoded 52-byte CRSF burst [arm_low, arm_high] AND successive chunks before wake
        //    on BOTH Biped and Quadruped from CompanionActive, Standing (Quadruped), and Crouching:
        //    MUST force T0 (Disarmed, TorqueOff, stand_continuity=false) on tick 5 ms and NEVER
        //    enter Crouching / ImpedanceControl on tick 5 ms or 6 ms!
        for domain in [VehicleDomain::Biped, VehicleDomain::Quadruped] {
            for delivery in [0u8, 1, 2] {
                // 0 = single 52-byte burst, 1 = two successive chunks before wake, 2 = stepped separately
                for start_phase in [0u8, 1, 2] {
                    if start_phase == 1 && domain == VehicleDomain::Biped {
                        continue;
                    }
                    let mut node = VirtualReflexNode::with_rc_policy(domain, RcPolicy::Optional);
                    let mut seq = 1u32;
                    feed_stats(&mut node, 1_000, &mut rc_buf);
                    let f_low = encode_rc_frame(false, false, false, CRSF_TICKS_MID, &mut rc_buf);
                    node.feed_rc_bytes(1_000, &f_low);
                    send_cmd(
                        &mut node,
                        1_000,
                        &mut seq,
                        CompanionMode::HoldPosition,
                        &mut wire_buf,
                    );
                    let _ = node.step_1khz(1_000);

                    feed_stats(&mut node, 2_000, &mut rc_buf);
                    let f_hi = encode_rc_frame(true, false, false, CRSF_TICKS_MID, &mut rc_buf);
                    node.feed_rc_bytes(2_000, &f_hi);
                    send_cmd(
                        &mut node,
                        2_000,
                        &mut seq,
                        CompanionMode::HoldPosition,
                        &mut wire_buf,
                    );
                    let (armed, _) = node.step_1khz(2_000);
                    assert!(armed.armed);

                    match start_phase {
                        0 => {
                            // CompanionActive
                            send_cmd(
                                &mut node,
                                3_000,
                                &mut seq,
                                CompanionMode::LeggedJointTargets(active_target(0x0001)),
                                &mut wire_buf,
                            );
                            let _ = node.step_1khz(3_000);
                            assert_eq!(
                                node.last_legged_output().unwrap().phase,
                                LeggedPosturePhase::CompanionActive
                            );
                        }
                        1 => {
                            // Standing (Quadruped)
                            feed_stats(&mut node, 3_000, &mut rc_buf);
                            let f_st =
                                encode_rc_frame(true, true, true, CRSF_TICKS_MID, &mut rc_buf);
                            node.feed_rc_bytes(3_000, &f_st);
                            let _ = node.step_1khz(3_000);
                            assert_eq!(
                                node.last_legged_output().unwrap().phase,
                                LeggedPosturePhase::Standing
                            );
                        }
                        _ => {
                            // Crouching
                            send_cmd(
                                &mut node,
                                3_000,
                                &mut seq,
                                CompanionMode::LeggedJointTargets(active_target(0x0001)),
                                &mut wire_buf,
                            );
                            let _ = node.step_1khz(3_000);
                            send_cmd(
                                &mut node,
                                4_000,
                                &mut seq,
                                CompanionMode::BellyFlopPerch,
                                &mut wire_buf,
                            );
                            let _ = node.step_1khz(4_000);
                            assert!(matches!(
                                node.last_legged_output().unwrap().phase,
                                LeggedPosturePhase::Crouching { .. }
                            ));
                        }
                    }

                    feed_stats(&mut node, 5_000, &mut rc_buf);
                    let low_ovr = encode_rc_frame(false, true, false, CRSF_TICKS_MID, &mut rc_buf);
                    let hi_ovr = encode_rc_frame(true, true, false, CRSF_TICKS_MID, &mut rc_buf);
                    assert_eq!(low_ovr.len() + hi_ovr.len(), 52);

                    match delivery {
                        0 => {
                            let mut burst = Vec::with_capacity(52);
                            burst.extend_from_slice(&low_ovr);
                            burst.extend_from_slice(&hi_ovr);
                            node.feed_rc_bytes(5_000, &burst);
                            let _ = node.step_1khz(5_000);
                            let l5 = node.last_legged_output().unwrap();
                            assert_eq!(l5.phase, LeggedPosturePhase::Disarmed);
                            assert_eq!(l5.command.mode, JointOutputMode::TorqueOff);
                            assert!(!l5.stand_continuity);

                            let (o6, _) = node.step_1khz(6_000);
                            assert!(o6.armed);
                            let l6 = node.last_legged_output().unwrap();
                            assert_eq!(l6.phase, LeggedPosturePhase::ArmedIdle);
                            assert_eq!(l6.command.mode, JointOutputMode::TorqueOff);
                        }
                        1 => {
                            // Two successive RX chunks before the next step/wake.
                            node.feed_rc_bytes(5_000, &low_ovr);
                            node.feed_rc_bytes(5_100, &hi_ovr);
                            let _ = node.step_1khz(5_200);
                            let l5 = node.last_legged_output().unwrap();
                            assert_eq!(l5.phase, LeggedPosturePhase::Disarmed);
                            assert_eq!(l5.command.mode, JointOutputMode::TorqueOff);
                            assert!(!l5.stand_continuity);

                            let _ = node.step_1khz(6_200);
                            let l6 = node.last_legged_output().unwrap();
                            assert_eq!(l6.phase, LeggedPosturePhase::ArmedIdle);
                            assert_eq!(l6.command.mode, JointOutputMode::TorqueOff);
                        }
                        _ => {
                            // Separate ticks.
                            node.feed_rc_bytes(5_000, &low_ovr);
                            let (o5, _) = node.step_1khz(5_000);
                            assert!(!o5.armed);
                            assert_eq!(
                                node.last_legged_output().unwrap().command.mode,
                                JointOutputMode::TorqueOff
                            );
                            node.feed_rc_bytes(6_000, &hi_ovr);
                            let (o6, _) = node.step_1khz(6_000);
                            assert!(o6.armed);
                            assert_eq!(
                                node.last_legged_output().unwrap().phase,
                                LeggedPosturePhase::ArmedIdle
                            );
                        }
                    }
                }
            }
        }

        // 1b. Quadruped Standing -> 52-byte CRSF burst [arm_low, arm_high (stand=true, centered)]
        //     forces T0 (Disarmed, TorqueOff, stand_continuity=false) on tick 5 ms, and cold-start
        //     52-byte [arm_low, arm_high] still arms cleanly on both Biped and Quadruped!
        {
            let mut q =
                VirtualReflexNode::with_rc_policy(VehicleDomain::Quadruped, RcPolicy::Optional);
            feed_stats(&mut q, 1_000, &mut rc_buf);
            let f_low = encode_rc_frame(false, true, false, CRSF_TICKS_MID, &mut rc_buf);
            q.feed_rc_bytes(1_000, &f_low);
            let _ = q.step_1khz(1_000);
            feed_stats(&mut q, 2_000, &mut rc_buf);
            let f_st = encode_rc_frame(true, true, true, CRSF_TICKS_MID, &mut rc_buf);
            q.feed_rc_bytes(2_000, &f_st);
            let _ = q.step_1khz(2_000);
            assert_eq!(
                q.last_legged_output().unwrap().phase,
                LeggedPosturePhase::Standing
            );

            feed_stats(&mut q, 5_000, &mut rc_buf);
            let low_st = encode_rc_frame(false, true, true, CRSF_TICKS_MID, &mut rc_buf);
            let hi_st = encode_rc_frame(true, true, true, CRSF_TICKS_MID, &mut rc_buf);
            let mut burst = Vec::with_capacity(52);
            burst.extend_from_slice(&low_st);
            burst.extend_from_slice(&hi_st);
            q.feed_rc_bytes(5_000, &burst);
            let _ = q.step_1khz(5_000);
            let l5 = q.last_legged_output().unwrap();
            assert_eq!(l5.phase, LeggedPosturePhase::Disarmed);
            assert_eq!(l5.command.mode, JointOutputMode::TorqueOff);
            assert!(!l5.stand_continuity);

            // Next tick with deflected stick (roll max) MUST be denied because continuity cleared!
            feed_stats(&mut q, 6_000, &mut rc_buf);
            let hi_deflected =
                encode_rc_frame(true, true, true, bbcrsf::CRSF_TICKS_MAX, &mut rc_buf);
            q.feed_rc_bytes(6_000, &hi_deflected);
            let _ = q.step_1khz(6_000);
            let l6 = q.last_legged_output().unwrap();
            assert_eq!(l6.phase, LeggedPosturePhase::ArmedIdle);
            assert_eq!(l6.command.mode, JointOutputMode::TorqueOff);

            // Cold-start 52-byte [low, high (stand=true)] arms directly into Standing.
            let mut cold =
                VirtualReflexNode::with_rc_policy(VehicleDomain::Quadruped, RcPolicy::Optional);
            feed_stats(&mut cold, 1_000, &mut rc_buf);
            cold.feed_rc_bytes(1_000, &burst);
            let (co, _) = cold.step_1khz(1_000);
            assert!(co.armed);
            assert_eq!(
                cold.last_legged_output().unwrap().phase,
                LeggedPosturePhase::Standing
            );
        }

        // 2. Domain reconfiguration matrix (1 and 2 batched [low, high] bursts before tick 4 ms):
        //    assert exact agreement among live `node.mux().is_armed()`, returned `out.armed`,
        //    `env.is_armed()`, and decoded wire `McuTelemetry.armed` (plus `TorqueOff` on legged
        //    supervisors) across cross-legged, rigid-to-legged, legged-to-rigid, and rigid-to-rigid
        //    agreeing controls!
        let low_ovr_frame = encode_rc_frame(false, true, false, CRSF_TICKS_MID, &mut rc_buf);
        let hi_ovr_frame = encode_rc_frame(true, true, false, CRSF_TICKS_MID, &mut rc_buf);
        let mut single_burst = Vec::with_capacity(52);
        single_burst.extend_from_slice(&low_ovr_frame);
        single_burst.extend_from_slice(&hi_ovr_frame);

        for (start_d, target_d, expected_armed, expect_legged_out) in [
            (VehicleDomain::Biped, VehicleDomain::Quadruped, false, true),
            (VehicleDomain::Quadruped, VehicleDomain::Biped, false, true),
            (VehicleDomain::Rover, VehicleDomain::Biped, false, false),
            (VehicleDomain::Rover, VehicleDomain::Quadruped, false, false),
            (VehicleDomain::Biped, VehicleDomain::Rover, false, true),
            (VehicleDomain::Quadruped, VehicleDomain::Rover, false, true),
            // Rigid-to-rigid agreeing control (matches base `adf3c1f`: armed and agreeing everywhere).
            (VehicleDomain::Rover, VehicleDomain::Quadcopter, true, false),
        ] {
            for bursts in [1usize, 2] {
                let mut node = VirtualReflexNode::with_rc_policy(start_d, RcPolicy::Optional);
                node.mux_mut().set_domain(target_d);
                feed_stats(&mut node, 1_000, &mut rc_buf);
                let _ = node.step_1khz(1_000);
                let _ = node.step_1khz(2_000);
                let _ = node.step_1khz(3_000);

                feed_stats(&mut node, 4_000, &mut rc_buf);
                for _ in 0..bursts {
                    node.feed_rc_bytes(4_000, &single_burst);
                }
                let (out4, env4) = node.step_1khz(4_000);

                let mut mcu_tx = Vec::new();
                node.poll_companion_tx(4_050, &mut mcu_tx);
                let mut dec = bbwire::McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
                let mut wire_armed = None;
                for &b in &mcu_tx {
                    if let Some(Ok(bbwire::McuFrame::Telemetry(t))) = dec.push_byte(b) {
                        wire_armed = Some(t.armed);
                    }
                }
                let wire_armed = wire_armed.expect("4th tick emits 250 Hz McuTelemetry");
                assert_eq!(
                    out4.armed, expected_armed,
                    "{start_d:?}->{target_d:?} bursts={bursts}: out.armed"
                );
                assert_eq!(
                    env4.is_armed(),
                    expected_armed,
                    "{start_d:?}->{target_d:?} bursts={bursts}: env.is_armed()"
                );
                assert_eq!(
                    node.mux().is_armed(),
                    expected_armed,
                    "{start_d:?}->{target_d:?} bursts={bursts}: mux.is_armed()"
                );
                assert_eq!(
                    wire_armed, expected_armed,
                    "{start_d:?}->{target_d:?} bursts={bursts}: wire telemetry armed"
                );
                if expect_legged_out {
                    assert_eq!(
                        node.last_legged_output().unwrap().command.mode,
                        JointOutputMode::TorqueOff
                    );
                } else {
                    assert_eq!(node.last_legged_output(), None);
                }
            }
        }
    }

    // spec: crsf-mux / MCU-side IMU stationary proxy for network arming
    // spec: crsf-mux / Shared 4-step network-arm tick ordering in `bbcore::reflex::step_inputs`
    #[test]
    fn virtual_reflex_node_set_joint_telemetry_gates_network_arming_and_zero_vs_healthy_vbus() {
        use bbcore::{JointOutputMode, LeggedPosturePhase};
        use bbwire::{CompanionFrame, CompanionMode, PingFrame, encode_companion_frame};

        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut tx = Vec::new();

        for (domain, full_mask, healthy_vbus) in [
            (VehicleDomain::Biped, 0x1FFF_u16, [11_400_u16, 0]),
            (VehicleDomain::Quadruped, 0x0FFF_u16, [19_500_u16, 19_500]),
        ] {
            let setup_ready_node = |wire_buf: &mut [u8; MAX_WIRE_FRAME_LEN], tx: &mut Vec<u8>| {
                let mut node = VirtualReflexNode::with_physics_and_rc_policy(
                    domain,
                    RcPolicy::Optional,
                    SitlConfig::default(),
                );
                // 510 ms stationary IMU dwell (`1_000..=510_000 us`).
                for ms in 1..=510u64 {
                    let _ = node.step_1khz(ms * 1_000);
                }
                let nonce = node.wire_trunk().session_nonce();
                // Valid resident Pong at `510_050 us`.
                node.feed_companion_bytes(
                    510_000,
                    encode_companion_frame(
                        &CompanionFrame::Ping(PingFrame {
                            ping_seq: 7,
                            t1_companion_tx_us: 510_000,
                        }),
                        wire_buf,
                    )
                    .unwrap(),
                );
                tx.clear();
                node.poll_companion_tx(510_050, tx);

                // Prior Disarmed + neutral BellyFlopPerch.
                for (seq, t, mode) in [
                    (1u32, 510_200u64, CompanionMode::Disarmed),
                    (2u32, 510_500u64, CompanionMode::BellyFlopPerch),
                ] {
                    node.feed_companion_bytes(
                        t,
                        encode_companion_frame(
                            &CompanionFrame::Command(CompanionCommand {
                                seq,
                                mcu_session_nonce: nonce,
                                producer_mcu_us: t,
                                source_age_us: 0,
                                mode,
                            }),
                            wire_buf,
                        )
                        .unwrap(),
                    );
                    let _ = node.step_1khz(t);
                }
                (node, nonce)
            };

            let send_arm_at_511ms =
                |node: &mut VirtualReflexNode,
                 nonce: u32,
                 wire_buf: &mut [u8; MAX_WIRE_FRAME_LEN]| {
                    node.feed_companion_bytes(
                        510_900,
                        encode_companion_frame(
                            &CompanionFrame::ArmRequest(ArmRequestFrame {
                                seq: 1,
                                mcu_session_nonce: nonce,
                                timestamp_us: 510_900,
                                sync_ping_seq: 7,
                                sync_t3_mcu_us: 510_050,
                            }),
                            wire_buf,
                        )
                        .unwrap(),
                    );
                    node.step_1khz(511_000)
                };

            // 0. Default simulated joint telemetry (without set_joint_telemetry) has full
            //    domain active_mask and healthy rails and arms cleanly at 511 ms!
            {
                let (mut node, nonce) = setup_ready_node(&mut wire_buf, &mut tx);
                let (out, _) = send_arm_at_511ms(&mut node, nonce, &mut wire_buf);
                assert_eq!(node.take_last_arm_outcome(), Some(Ok(())));
                assert!(out.armed && node.mux().is_armed());
            }

            // 1. Moving joint (0.081 rad/s) -> VehicleNotStationary.
            {
                let (mut node, nonce) = setup_ready_node(&mut wire_buf, &mut tx);
                let mut moving = JointBusTelemetry {
                    uptime_us: 511_000,
                    active_mask: full_mask,
                    vbus_mv: healthy_vbus,
                    ..JointBusTelemetry::empty()
                };
                moving.vel_rad_s[0] = 0.081;
                node.set_joint_telemetry(moving);
                let (out, _) = send_arm_at_511ms(&mut node, nonce, &mut wire_buf);
                assert_eq!(
                    node.take_last_arm_outcome(),
                    Some(Err(NetworkArmReject::VehicleNotStationary))
                );
                assert!(!out.armed);
            }

            // 2. Missing joint bit 0 -> VehicleNotStationary.
            {
                let (mut node, nonce) = setup_ready_node(&mut wire_buf, &mut tx);
                node.set_joint_telemetry(JointBusTelemetry {
                    uptime_us: 511_000,
                    active_mask: full_mask & !0x0001,
                    vbus_mv: healthy_vbus,
                    ..JointBusTelemetry::empty()
                });
                let (out, _) = send_arm_at_511ms(&mut node, nonce, &mut wire_buf);
                assert_eq!(
                    node.take_last_arm_outcome(),
                    Some(Err(NetworkArmReject::VehicleNotStationary))
                );
                assert!(!out.armed);
            }

            // 3. Stale joint telemetry (age 20_001 us at 511_000 us) -> VehicleNotStationary.
            {
                let (mut node, nonce) = setup_ready_node(&mut wire_buf, &mut tx);
                node.set_joint_telemetry(JointBusTelemetry {
                    uptime_us: 511_000 - 20_001,
                    active_mask: full_mask,
                    vbus_mv: healthy_vbus,
                    ..JointBusTelemetry::empty()
                });
                let (out, _) = send_arm_at_511ms(&mut node, nonce, &mut wire_buf);
                assert_eq!(
                    node.take_last_arm_outcome(),
                    Some(Err(NetworkArmReject::VehicleNotStationary))
                );
                assert!(!out.armed);
            }

            // 4. Fresh quiet joints (age 20_000 us, |vel|=0.08) + zero/unmeasured VBUS [0, 0]:
            //    preliminary mux arm_outcome is Ok(()), immediately disarmed by supervisor!
            {
                let (mut node, nonce) = setup_ready_node(&mut wire_buf, &mut tx);
                let mut zero_vbus = JointBusTelemetry {
                    uptime_us: 511_000 - 20_000,
                    active_mask: full_mask,
                    vbus_mv: [0, 0],
                    ..JointBusTelemetry::empty()
                };
                zero_vbus.vel_rad_s[0] = 0.08;
                node.set_joint_telemetry(zero_vbus);
                let (out, _) = send_arm_at_511ms(&mut node, nonce, &mut wire_buf);
                assert_eq!(node.take_last_arm_outcome(), Some(Ok(())));
                assert!(!out.armed && !node.mux().is_armed());
                let lo = node.last_legged_output().unwrap();
                assert_eq!(lo.phase, LeggedPosturePhase::FaultLatchedTorqueOff);
                assert_eq!(lo.command.mode, JointOutputMode::TorqueOff);
            }

            // 5. Fresh quiet joints (age 20_000 us, |vel|=0.08) + healthy rails -> armed idle!
            {
                let (mut node, nonce) = setup_ready_node(&mut wire_buf, &mut tx);
                let mut ok_telem = JointBusTelemetry {
                    uptime_us: 511_000 - 20_000,
                    active_mask: full_mask,
                    vbus_mv: healthy_vbus,
                    ..JointBusTelemetry::empty()
                };
                ok_telem.vel_rad_s[0] = 0.08;
                node.set_joint_telemetry(ok_telem);
                let (out, _) = send_arm_at_511ms(&mut node, nonce, &mut wire_buf);
                assert_eq!(node.take_last_arm_outcome(), Some(Ok(())));
                assert!(out.armed && node.mux().is_armed());
                let lo = node.last_legged_output().unwrap();
                assert_eq!(lo.phase, LeggedPosturePhase::ArmedIdle);
                assert_eq!(lo.command.mode, JointOutputMode::TorqueOff);
            }
        }
    }

    #[derive(Debug)]
    struct ScriptedJointPlant {
        active_mask: u16,
        vbus_mv: [u16; 2],
        last_cmd: JointBusCommand,
        telemetry: JointBusTelemetry,
        step_calls: std::sync::Arc<std::sync::atomic::AtomicU32>,
        fail_after_steps: Option<u32>,
        return_nan_after_steps: Option<u32>,
    }

    impl ScriptedJointPlant {
        fn new(
            active_mask: u16,
            vbus_mv: [u16; 2],
        ) -> (Self, std::sync::Arc<std::sync::atomic::AtomicU32>) {
            let calls = std::sync::Arc::new(std::sync::atomic::AtomicU32::new(0));
            let telemetry = JointBusTelemetry {
                uptime_us: 0,
                active_mask,
                vbus_mv,
                ..JointBusTelemetry::empty()
            };
            (
                Self {
                    active_mask,
                    vbus_mv,
                    last_cmd: JointBusCommand::torque_off(),
                    telemetry,
                    step_calls: calls.clone(),
                    fail_after_steps: None,
                    return_nan_after_steps: None,
                },
                calls,
            )
        }
    }

    impl bbcore::JointBus for ScriptedJointPlant {
        type Error = JointPlantError;

        fn write_command(&mut self, cmd: &JointBusCommand) -> Result<(), Self::Error> {
            self.last_cmd = *cmd;
            Ok(())
        }

        fn read_telemetry(&mut self) -> Result<JointBusTelemetry, Self::Error> {
            Ok(self.telemetry)
        }
    }

    impl JointPlant for ScriptedJointPlant {
        fn step_plant(
            &mut self,
            now_us: u64,
            _dt_us: u64,
        ) -> Result<PlantImuState, JointPlantError> {
            let n = self
                .step_calls
                .fetch_add(1, std::sync::atomic::Ordering::SeqCst)
                + 1;
            if self.fail_after_steps.is_some_and(|lim| n > lim) {
                return Err(JointPlantError::Timeout);
            }
            let mut pos = self.telemetry.pos_rad;
            if self.last_cmd.mode == JointOutputMode::ImpedanceControl {
                for (i, dst) in pos.iter_mut().enumerate() {
                    if (self.active_mask & (1u16 << i)) != 0 {
                        *dst = self.last_cmd.targets[i].pos_rad;
                    }
                }
            }
            if self.return_nan_after_steps.is_some_and(|lim| n > lim) {
                pos[0] = f32::NAN;
            }
            self.telemetry = JointBusTelemetry {
                uptime_us: now_us,
                active_mask: self.active_mask,
                pos_rad: pos,
                vel_rad_s: [0.0; MAX_JOINTS],
                trq_nm: [0.0; MAX_JOINTS],
                vbus_mv: self.vbus_mv,
                temp_c: [30; MAX_JOINTS],
                fault: [0; MAX_JOINTS],
            };
            Ok(PlantImuState::level_stationary(now_us))
        }
    }

    // spec: sitl-physics / `VirtualReflexNode` `200 Hz` `JointBus` plant coupling and `JointTelemetry` wire emission
    #[test]
    fn with_joint_plant_rejects_invalid_domains_runs_200hz_bus_prioritizes_pong_and_handles_fault_crouch()
     {
        use bbcore::LeggedPosturePhase;
        use bbwire::LeggedJointTargets;

        let (p0, _) = ScriptedJointPlant::new(0x0001, [11_400, 0]);
        assert_eq!(
            VirtualReflexNode::with_joint_plant(
                VehicleDomain::Rover,
                RcPolicy::Required,
                LeggedSupervisorConfig::phonebot_biped_default(),
                Box::new(p0),
            )
            .unwrap_err(),
            JointPlantError::NonLeggedDomain
        );
        let (p1, _) = ScriptedJointPlant::new(0x0001, [11_400, 0]);
        assert_eq!(
            VirtualReflexNode::with_joint_plant(
                VehicleDomain::Biped,
                RcPolicy::Required,
                LeggedSupervisorConfig::quadruped_default(),
                Box::new(p1),
            )
            .unwrap_err(),
            JointPlantError::DomainMismatch
        );

        // 1. Healthy 200 Hz bus cadence, Pong/Hello priority ahead of JointTelemetry, and live plant IMU.
        let mut q_rest = [0.0f32; MAX_JOINTS];
        q_rest[0] = -0.3;
        q_rest[2] = -0.2;
        let cfg = LeggedSupervisorConfig::new(
            VehicleDomain::Biped,
            1,
            10_200,
            0x0005,
            q_rest,
            [0.0; MAX_JOINTS],
            0.6,
            1.8,
            1.0,
            1.0,
        )
        .unwrap();
        let (mut plant, step_calls) = ScriptedJointPlant::new(0x0005, [11_400, 0]);
        plant.fail_after_steps = Some(10); // fail on 11th 200 Hz step (tick 50 -> now_us = 51_000)
        let mut node = VirtualReflexNode::with_joint_plant(
            VehicleDomain::Biped,
            RcPolicy::Required,
            cfg,
            Box::new(plant),
        )
        .unwrap();
        let mut crsf_buf = [0u8; CRSF_MAX_PACKET_LEN];
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut tx = Vec::new();
        let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();

        // Feed a Ping before tick 0 (now_us = 1_000) so Pong + Hello + JointTelemetry compete on poll.
        let ping = CompanionFrame::Ping(PingFrame {
            ping_seq: 7,
            t1_companion_tx_us: 900,
        });
        node.feed_companion_bytes(1_000, encode_companion_frame(&ping, &mut wire_buf).unwrap());
        let _ = node.step_1khz(1_000);
        assert_eq!(step_calls.load(std::sync::atomic::Ordering::SeqCst), 1);
        assert!(node.pending_joint_telemetry().is_some());
        node.poll_companion_tx(1_000, &mut tx);
        let mut kinds = Vec::new();
        for &b in &tx {
            if let Some(Ok(frame)) = dec.push_byte(b) {
                let tag = match frame {
                    McuFrame::Pong(_) => "pong",
                    McuFrame::Hello(_) => "hello",
                    McuFrame::ParamSnapshot(_) => "param",
                    McuFrame::Telemetry(_) => "telem",
                    McuFrame::JointTelemetry(jt) => {
                        assert_eq!(jt.kp_scale_f32()[0], 0.0);
                        assert_eq!(jt.kp_scale_f32()[2], 0.0);
                        "jt"
                    }
                };
                kinds.push(tag);
            }
        }
        assert_eq!(kinds, vec!["pong", "hello", "param", "jt"]);

        // Arm cleanly on RC against neutral HoldPosition, then enter CompanionActive at pos = +0.4.
        let hold = CompanionFrame::Command(CompanionCommand {
            seq: 1,
            mcu_session_nonce: 1,
            producer_mcu_us: 2_000,
            source_age_us: 0,
            mode: CompanionMode::HoldPosition,
        });
        node.feed_companion_bytes(2_000, encode_companion_frame(&hold, &mut wire_buf).unwrap());
        node.feed_rc_bytes(
            2_000,
            &rc_with_stats(992, 992, 992, 992, false, false, &mut crsf_buf),
        );
        let _ = node.step_1khz(2_000);
        node.feed_rc_bytes(
            3_000,
            &rc_with_stats(992, 992, 992, 992, true, false, &mut crsf_buf),
        );
        let (arm_out, _) = node.step_1khz(3_000);
        assert!(arm_out.armed);

        let mut target_pos = [0.0f32; MAX_JOINTS];
        target_pos[0] = 0.4;
        target_pos[2] = 0.25;
        let leg_targets = LeggedJointTargets::from_physical(
            0x0005,
            &target_pos,
            &[0.0; MAX_JOINTS],
            &[0.0; MAX_JOINTS],
            &[1.0; MAX_JOINTS],
            &[0.5; MAX_JOINTS],
        )
        .unwrap();
        let active_cmd = CompanionFrame::Command(CompanionCommand {
            seq: 2,
            mcu_session_nonce: 1,
            producer_mcu_us: 4_000,
            source_age_us: 0,
            mode: CompanionMode::LeggedJointTargets(leg_targets),
        });
        node.feed_companion_bytes(
            4_000,
            encode_companion_frame(&active_cmd, &mut wire_buf).unwrap(),
        );

        let mut saw_live_imu_telem = false;
        let mut jt_count = 0u32;
        for tick in 4..=50u64 {
            let now_us = tick * 1_000;
            if tick.is_multiple_of(20) {
                node.feed_rc_bytes(
                    now_us,
                    &rc_with_stats(992, 992, 992, 992, true, false, &mut crsf_buf),
                );
            }
            let _ = node.step_1khz(now_us);
            tx.clear();
            node.poll_companion_tx(now_us, &mut tx);
            for &b in &tx {
                if let Some(Ok(frame)) = dec.push_byte(b) {
                    match frame {
                        McuFrame::Telemetry(t) => {
                            if matches!(
                                t.imu,
                                bbwire::ImuTelemetry::Sample {
                                    latest_read_ok: true,
                                    ..
                                }
                            ) {
                                saw_live_imu_telem = true;
                            }
                        }
                        McuFrame::JointTelemetry(jt) => {
                            assert!((jt.kp_scale_f32()[0] - 1.0).abs() < 0.02);
                            assert!((jt.kp_scale_f32()[2] - 1.0).abs() < 0.02);
                            assert!((jt.kd_scale_f32()[2] - 0.5).abs() < 0.02);
                            assert_eq!(jt.kp_scale_f32()[1], 0.0);
                            assert_eq!(jt.kd_scale_f32()[1], 0.0);
                            jt_count += 1;
                        }
                        _ => {}
                    }
                }
            }
        }
        assert!(saw_live_imu_telem);
        assert_eq!(step_calls.load(std::sync::atomic::Ordering::SeqCst), 10);
        assert_eq!(jt_count, 9); // ticks 5, 10, ..., 45 (tick 0 already drained above)
        assert_eq!(
            node.last_legged_output().unwrap().phase,
            LeggedPosturePhase::CompanionActive
        );

        // Tick 50 (now_us = 51_000) triggers 11th 200 Hz bus step -> plant error -> discards
        // pending joint TX, marks IMU unreadable, supplies empty telemetry (vbus_mv = [0, 0]).
        let _ = node.step_1khz(51_000);
        assert!(node.pending_joint_telemetry().is_none());
        assert_eq!(*node.joint_telemetry(), JointBusTelemetry::empty());

        // Next 1 kHz tick (52_000): supervisor sees vbus_mv = [0, 0], latches low VBUS (Row T1),
        // and starts a locked crouch from last_commanded_pos (+0.4 rad) toward q_belly_rest (-0.3).
        let (crouch_out, _) = node.step_1khz(52_000);
        assert!(crouch_out.armed);
        let lo = node.last_legged_output().unwrap();
        assert!(lo.vbus_cutoff_latched);
        assert_eq!(
            lo.phase,
            LeggedPosturePhase::Crouching {
                start_us: 52_000,
                lock_until_disarm: true,
            }
        );
        assert!((lo.command.targets[0].pos_rad - 0.4).abs() < 1e-3);

        // Next 250 Hz McuTelemetry (tick 52 -> 53_000, then 55 -> 56_000) reports IMU read_ok = false.
        let mut saw_unreadable_imu = false;
        for t in 53..=56u64 {
            let _ = node.step_1khz(t * 1_000);
            tx.clear();
            node.poll_companion_tx(t * 1_000, &mut tx);
            for &b in &tx {
                if let Some(Ok(McuFrame::Telemetry(mt))) = dec.push_byte(b)
                    && matches!(
                        mt.imu,
                        bbwire::ImuTelemetry::Sample {
                            latest_read_ok: false,
                            ..
                        }
                    )
                {
                    saw_unreadable_imu = true;
                }
            }
        }
        assert!(saw_unreadable_imu);

        // 2. Plant error while ArmedIdle disarms on the next tick (Row T2).
        let (mut idle_plant, _) = ScriptedJointPlant::new(0x0005, [11_400, 0]);
        idle_plant.return_nan_after_steps = Some(1); // quantization fails on 2nd 200 Hz step (tick 5)
        let mut idle_node = VirtualReflexNode::with_joint_plant(
            VehicleDomain::Biped,
            RcPolicy::Required,
            cfg,
            Box::new(idle_plant),
        )
        .unwrap();
        let _ = idle_node.step_1khz(1_000);
        idle_node
            .feed_companion_bytes(2_000, encode_companion_frame(&hold, &mut wire_buf).unwrap());
        idle_node.feed_rc_bytes(
            2_000,
            &rc_with_stats(992, 992, 992, 992, false, false, &mut crsf_buf),
        );
        let _ = idle_node.step_1khz(2_000);
        idle_node.feed_rc_bytes(
            3_000,
            &rc_with_stats(992, 992, 992, 992, true, false, &mut crsf_buf),
        );
        let (idle_arm, _) = idle_node.step_1khz(3_000);
        assert!(idle_arm.armed);
        let _ = idle_node.step_1khz(4_000);
        let _ = idle_node.step_1khz(5_000);
        // Tick 5 (now_us = 6_000): 2nd 200 Hz bus cycle hits NaN -> empty telemetry.
        let _ = idle_node.step_1khz(6_000);
        assert!(idle_node.pending_joint_telemetry().is_none());
        assert_eq!(*idle_node.joint_telemetry(), JointBusTelemetry::empty());
        // Tick 6 (now_us = 7_000): ArmedIdle + vbus_mv=[0,0] -> Row T2 immediate FaultLatchedTorqueOff + disarm.
        let (disarmed_out, _) = idle_node.step_1khz(7_000);
        assert!(!disarmed_out.armed && !idle_node.mux().is_armed());
        assert_eq!(
            idle_node.last_legged_output().unwrap().phase,
            LeggedPosturePhase::FaultLatchedTorqueOff
        );
    }

    #[derive(Debug)]
    struct FaultableImuPlant {
        active_mask: u16,
        vbus_mv: [u16; 2],
        fail_write: bool,
        fail_step: bool,
        fail_read: bool,
        nan_joint_pos: bool,
        next_imu: PlantImuState,
        follow_now_us: bool,
        jt_uptime_override: Option<u64>,
        vel_rad_s: [f32; MAX_JOINTS],
        telemetry: JointBusTelemetry,
    }

    impl FaultableImuPlant {
        fn new(active_mask: u16, vbus_mv: [u16; 2]) -> Self {
            Self {
                active_mask,
                vbus_mv,
                fail_write: false,
                fail_step: false,
                fail_read: false,
                nan_joint_pos: false,
                next_imu: PlantImuState::level_stationary(0),
                follow_now_us: true,
                jt_uptime_override: None,
                vel_rad_s: [0.0; MAX_JOINTS],
                telemetry: JointBusTelemetry {
                    uptime_us: 0,
                    active_mask,
                    vbus_mv,
                    ..JointBusTelemetry::empty()
                },
            }
        }
    }

    impl bbcore::JointBus for FaultableImuPlant {
        type Error = JointPlantError;

        fn write_command(&mut self, _cmd: &JointBusCommand) -> Result<(), Self::Error> {
            if self.fail_write {
                Err(JointPlantError::Transport("write fault".to_string()))
            } else {
                Ok(())
            }
        }

        fn read_telemetry(&mut self) -> Result<JointBusTelemetry, Self::Error> {
            if self.fail_read {
                Err(JointPlantError::Transport("read fault".to_string()))
            } else {
                Ok(self.telemetry)
            }
        }
    }

    impl JointPlant for FaultableImuPlant {
        fn step_plant(
            &mut self,
            now_us: u64,
            _dt_us: u64,
        ) -> Result<PlantImuState, JointPlantError> {
            if self.fail_step {
                return Err(JointPlantError::Timeout);
            }
            let mut pos = [0.0f32; MAX_JOINTS];
            if self.nan_joint_pos {
                pos[0] = f32::NAN;
            }
            self.telemetry = JointBusTelemetry {
                uptime_us: self.jt_uptime_override.unwrap_or(now_us),
                active_mask: self.active_mask,
                pos_rad: pos,
                vel_rad_s: self.vel_rad_s,
                trq_nm: [0.0; MAX_JOINTS],
                vbus_mv: self.vbus_mv,
                temp_c: [30; MAX_JOINTS],
                fault: [0; MAX_JOINTS],
            };
            let mut imu = self.next_imu;
            if self.follow_now_us {
                imu.sample_mcu_us = now_us;
            }
            Ok(imu)
        }
    }

    #[derive(Debug)]
    struct SharedFaultablePlant(std::sync::Arc<std::sync::Mutex<FaultableImuPlant>>);

    impl bbcore::JointBus for SharedFaultablePlant {
        type Error = JointPlantError;

        fn write_command(&mut self, cmd: &JointBusCommand) -> Result<(), Self::Error> {
            self.0.lock().unwrap().write_command(cmd)
        }

        fn read_telemetry(&mut self) -> Result<JointBusTelemetry, Self::Error> {
            self.0.lock().unwrap().read_telemetry()
        }
    }

    impl JointPlant for SharedFaultablePlant {
        fn step_plant(
            &mut self,
            now_us: u64,
            dt_us: u64,
        ) -> Result<PlantImuState, JointPlantError> {
            self.0.lock().unwrap().step_plant(now_us, dt_us)
        }
    }

    // spec: crsf-mux / MCU-side IMU stationary proxy for network arming
    // spec: sitl-physics / `VirtualReflexNode` `200 Hz` `JointBus` plant coupling and `JointTelemetry` wire emission
    #[test]
    fn joint_plant_stationary_detector_rejects_frozen_rollback_future_and_stale_imu_histories() {
        use bbwire::ArmRequestFrame;

        let biped_cfg = LeggedSupervisorConfig::phonebot_biped_default();
        let make_node = || {
            let inner = std::sync::Arc::new(std::sync::Mutex::new(FaultableImuPlant::new(
                biped_cfg.joint_mask(),
                [11_400, 0],
            )));
            let node = VirtualReflexNode::with_joint_plant(
                VehicleDomain::Biped,
                RcPolicy::Optional,
                biped_cfg,
                Box::new(SharedFaultablePlant(inner.clone())),
            )
            .unwrap();
            (node, inner)
        };

        let attempt_network_arm = |node: &mut VirtualReflexNode, base_us: u64| {
            let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
            let mut tx = Vec::new();
            let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
            let nonce = node.wire_trunk().session_nonce();

            // Ping -> Pong at base_us so ClockSync proof is fresh and resident.
            let ping = CompanionFrame::Ping(PingFrame {
                ping_seq: 11,
                t1_companion_tx_us: base_us,
            });
            node.feed_companion_bytes(base_us, encode_companion_frame(&ping, &mut wire).unwrap());
            let _ = node.step_1khz(base_us);
            node.poll_companion_tx(base_us, &mut tx);
            let mut pong_t3 = None;
            for &b in &tx {
                if let Some(Ok(McuFrame::Pong(p))) = dec.push_byte(b) {
                    pong_t3 = Some(p.t3_mcu_tx_us);
                }
            }
            let t3 = pong_t3.expect("Pong response");

            // Disarmed at base_us + 1_000, then BellyFlopPerch at base_us + 2_000, then ArmRequest at base_us + 3_000.
            let dis = CompanionFrame::Command(CompanionCommand {
                seq: 1,
                mcu_session_nonce: nonce,
                producer_mcu_us: base_us + 1_000,
                source_age_us: 0,
                mode: CompanionMode::Disarmed,
            });
            node.feed_companion_bytes(
                base_us + 1_000,
                encode_companion_frame(&dis, &mut wire).unwrap(),
            );
            let _ = node.step_1khz(base_us + 1_000);

            let perch = CompanionFrame::Command(CompanionCommand {
                seq: 2,
                mcu_session_nonce: nonce,
                producer_mcu_us: base_us + 2_000,
                source_age_us: 0,
                mode: CompanionMode::BellyFlopPerch,
            });
            node.feed_companion_bytes(
                base_us + 2_000,
                encode_companion_frame(&perch, &mut wire).unwrap(),
            );
            let _ = node.step_1khz(base_us + 2_000);

            let arm = CompanionFrame::ArmRequest(ArmRequestFrame {
                seq: 1,
                mcu_session_nonce: nonce,
                timestamp_us: base_us + 3_000,
                sync_ping_seq: 11,
                sync_t3_mcu_us: t3,
            });
            node.feed_companion_bytes(
                base_us + 3_000,
                encode_companion_frame(&arm, &mut wire).unwrap(),
            );
            let (out, _) = node.step_1khz(base_us + 3_000);
            (node.take_last_arm_outcome(), out.armed)
        };

        // 1. Fresh advancing 200 Hz IMU history for >= 500 ms arms cleanly.
        {
            let (mut node, _) = make_node();
            for ms in 1..=509u64 {
                let _ = node.step_1khz(ms * 1_000);
            }
            let (res, armed) = attempt_network_arm(&mut node, 510_000);
            assert_eq!(res, Some(Ok(())));
            assert!(armed);
        }

        // 2. Frozen IMU stamped 1_000 us continuously while joints stay fresh -> rejected!
        {
            let (mut node, plant) = make_node();
            {
                let mut g = plant.lock().unwrap();
                g.follow_now_us = false;
                g.next_imu = PlantImuState::level_stationary(1_000);
            }
            for ms in 1..=509u64 {
                let _ = node.step_1khz(ms * 1_000);
            }
            let (res, armed) = attempt_network_arm(&mut node, 510_000);
            assert_eq!(res, Some(Err(NetworkArmReject::VehicleNotStationary)));
            assert!(!armed);
        }

        // 3. Exact 20_000 us vs 20_001 us staleness boundary after >= 500 ms valid quiet dwell.
        {
            let (mut node, plant) = make_node();
            for ms in 1..=501u64 {
                let _ = node.step_1khz(ms * 1_000);
            }
            // Freeze IMU sample timestamp at 501_000 us (last valid 200 Hz sample was at ms=501, tick 500).
            {
                let mut g = plant.lock().unwrap();
                g.follow_now_us = false;
                g.next_imu = PlantImuState::level_stationary(501_000);
            }
            for ms in 502..=517u64 {
                let _ = node.step_1khz(ms * 1_000);
            }
            // base_us = 518_000 -> ArmRequest at 521_000 (age = 521_000 - 501_000 = 20_000 us <= 20_000 -> OK).
            let (res_ok, armed_ok) = attempt_network_arm(&mut node, 518_000);
            assert_eq!(res_ok, Some(Ok(())));
            assert!(armed_ok);
        }
        {
            let (mut node, plant) = make_node();
            for ms in 1..=501u64 {
                let _ = node.step_1khz(ms * 1_000);
            }
            {
                let mut g = plant.lock().unwrap();
                g.follow_now_us = false;
                g.next_imu = PlantImuState::level_stationary(501_000);
            }
            for ms in 502..=518u64 {
                let _ = node.step_1khz(ms * 1_000);
            }
            // base_us = 518_001 -> ArmRequest at 521_001 (age = 20_001 us > 20_000 -> rejected).
            let (res_stale, armed_stale) = attempt_network_arm(&mut node, 518_001);
            assert_eq!(res_stale, Some(Err(NetworkArmReject::VehicleNotStationary)));
            assert!(!armed_stale);
        }

        // 4. Timestamp rollback after >= 500 ms valid dwell resets detector -> rejected!
        {
            let (mut node, plant) = make_node();
            for ms in 1..=505u64 {
                let _ = node.step_1khz(ms * 1_000);
            }
            {
                let mut g = plant.lock().unwrap();
                g.follow_now_us = false;
                g.next_imu = PlantImuState::level_stationary(500_000); // rolls back from 501_000
            }
            for ms in 506..=509u64 {
                let _ = node.step_1khz(ms * 1_000);
            }
            let (res_rb, armed_rb) = attempt_network_arm(&mut node, 510_000);
            assert_eq!(res_rb, Some(Err(NetworkArmReject::VehicleNotStationary)));
            assert!(!armed_rb);
        }

        // 5. Future IMU timestamp (now_us + 1) after >= 500 ms valid dwell resets detector -> rejected!
        {
            let (mut node, plant) = make_node();
            for ms in 1..=505u64 {
                let _ = node.step_1khz(ms * 1_000);
            }
            {
                let mut g = plant.lock().unwrap();
                g.follow_now_us = false;
                g.next_imu = PlantImuState::level_stationary(506_001); // future at ms=506 (tick 505)
            }
            let _ = node.step_1khz(506_000);
            {
                let mut g = plant.lock().unwrap();
                g.follow_now_us = true;
            }
            for ms in 507..=509u64 {
                let _ = node.step_1khz(ms * 1_000);
            }
            let (res_fut, armed_fut) = attempt_network_arm(&mut node, 510_000);
            assert_eq!(res_fut, Some(Err(NetworkArmReject::VehicleNotStationary)));
            assert!(!armed_fut);
        }
    }

    // spec: wire-link / Explicit IMU measurement availability, sample age, and fault count in McuTelemetry
    // spec: sitl-physics / `VirtualReflexNode` `200 Hz` `JointBus` plant coupling and `JointTelemetry` wire emission
    #[test]
    fn joint_plant_imu_tracker_emits_unavailable_before_first_valid_preserves_last_good_on_all_faults_and_recovers()
     {
        let biped_cfg = LeggedSupervisorConfig::phonebot_biped_default();
        let decode_latest_telem = |node: &mut VirtualReflexNode, now_us: u64| {
            let mut tx = Vec::new();
            let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
            node.poll_companion_tx(now_us, &mut tx);
            let mut out = None;
            for &b in &tx {
                if let Some(Ok(McuFrame::Telemetry(t))) = dec.push_byte(b) {
                    out = Some(t);
                }
            }
            out
        };

        // 1. Initial write, step, read, quantization, unreadable, and invalid-IMU failures MUST
        //    emit ImuTelemetry::Unavailable (never fabricated stationary zeros!).
        for initial_fault in 0..6 {
            let inner = std::sync::Arc::new(std::sync::Mutex::new(FaultableImuPlant::new(
                biped_cfg.joint_mask(),
                [11_400, 0],
            )));
            {
                let mut g = inner.lock().unwrap();
                match initial_fault {
                    0 => g.fail_write = true,
                    1 => g.fail_step = true,
                    2 => g.fail_read = true,
                    3 => g.nan_joint_pos = true,
                    4 => {
                        g.next_imu = PlantImuState {
                            sample_mcu_us: 1_000,
                            read_ok: false,
                            quat_wxyz: [0.0, 1.0, 0.0, 0.0],
                            body_rates_rad_s: [9.0, 0.0, 0.0],
                            accel_body_m_s2: [0.0, 0.0, -9.806_65],
                            temp_c: 40.0,
                        };
                    }
                    _ => {
                        g.next_imu = PlantImuState {
                            sample_mcu_us: 1_000,
                            read_ok: true,
                            quat_wxyz: [0.0; 4], // degenerate quaternion
                            body_rates_rad_s: [0.0; 3],
                            accel_body_m_s2: [0.0, 0.0, -9.806_65],
                            temp_c: 25.0,
                        };
                    }
                }
            }
            let mut node = VirtualReflexNode::with_joint_plant(
                VehicleDomain::Biped,
                RcPolicy::Required,
                biped_cfg,
                Box::new(SharedFaultablePlant(inner)),
            )
            .unwrap();
            for ms in 1..=4u64 {
                let _ = node.step_1khz(ms * 1_000);
            }
            let t = decode_latest_telem(&mut node, 4_000).expect("McuTelemetry at 4 ms");
            assert_eq!(
                t.imu,
                bbwire::ImuTelemetry::Unavailable,
                "initial fault case {initial_fault} must stay Unavailable"
            );
            assert_eq!(t.fresh_body_rates(50_000), None);
        }

        // 2. After a valid sample at 1_000 us with distinctive values & quaternion, subsequent
        //    write/step/read/quantization failures and unreadable (9 rad/s) / invalid IMU payloads
        //    must preserve the last good sample's original values, quat, and timestamp with
        //    latest_read_ok=false, then recover cleanly on a new valid read.
        let inner = std::sync::Arc::new(std::sync::Mutex::new(FaultableImuPlant::new(
            biped_cfg.joint_mask(),
            [11_400, 0],
        )));
        let good_quat = [0.968_912_4, 0.0, 0.247_403_96, 0.0];
        let good_gyro = [0.02, -0.03, 0.04];
        let good_accel = [0.2, -0.1, -9.8];
        {
            let mut g = inner.lock().unwrap();
            g.next_imu = PlantImuState {
                sample_mcu_us: 1_000,
                read_ok: true,
                quat_wxyz: good_quat,
                body_rates_rad_s: good_gyro,
                accel_body_m_s2: good_accel,
                temp_c: 29.5,
            };
        }
        let mut node = VirtualReflexNode::with_joint_plant(
            VehicleDomain::Biped,
            RcPolicy::Required,
            biped_cfg,
            Box::new(SharedFaultablePlant(inner.clone())),
        )
        .unwrap();
        for ms in 1..=4u64 {
            let _ = node.step_1khz(ms * 1_000);
        }
        let t_good = decode_latest_telem(&mut node, 4_000).unwrap();
        assert_eq!(t_good.quat_wxyz, good_quat);
        assert_eq!(
            t_good.imu,
            bbwire::ImuTelemetry::Sample {
                sample_mcu_us: 1_000,
                latest_read_ok: true,
                body_rates_rad_s: good_gyro,
                accel_body_m_s2: good_accel,
                temp_c: 29.5,
            }
        );

        // Inject each subsequent fault on successive 200 Hz cycles (ticks 5, 10, 15, 20, 25, 30):
        let mut tick_ms = 5u64;
        for fault_case in 0..6 {
            {
                let mut g = inner.lock().unwrap();
                g.fail_write = false;
                g.fail_step = false;
                g.fail_read = false;
                g.nan_joint_pos = false;
                g.follow_now_us = true;
                g.next_imu = PlantImuState {
                    sample_mcu_us: 0,
                    read_ok: true,
                    quat_wxyz: [0.0, 0.0, 0.0, 1.0],
                    body_rates_rad_s: [9.0, 9.0, 9.0],
                    accel_body_m_s2: [5.0, 5.0, 5.0],
                    temp_c: 99.0,
                };
                match fault_case {
                    0 => g.fail_write = true,
                    1 => g.fail_step = true,
                    2 => g.fail_read = true,
                    3 => g.nan_joint_pos = true,
                    4 => g.next_imu.read_ok = false, // unreadable read with 9 rad/s payload
                    _ => g.next_imu.body_rates_rad_s[0] = f32::NAN,
                }
            }
            for _ in 0..5 {
                let _ = node.step_1khz(tick_ms * 1_000);
                tick_ms += 1;
            }
            let poll_us = (tick_ms - 1) * 1_000;
            let t_miss = decode_latest_telem(&mut node, poll_us).expect("McuTelemetry");
            assert_eq!(
                t_miss.quat_wxyz, good_quat,
                "fault case {fault_case} overwrote last good quaternion"
            );
            assert_eq!(
                t_miss.imu,
                bbwire::ImuTelemetry::Sample {
                    sample_mcu_us: 1_000,
                    latest_read_ok: false,
                    body_rates_rad_s: good_gyro,
                    accel_body_m_s2: good_accel,
                    temp_c: 29.5,
                },
                "fault case {fault_case} must preserve last good sample with latest_read_ok=false"
            );
        }

        // Recovery on the next 200 Hz cycle restores latest_read_ok = true with new payload & timestamp.
        let rec_quat = [1.0, 0.0, 0.0, 0.0];
        let rec_gyro = [-0.01, 0.01, 0.0];
        let rec_accel = [0.0, 0.0, -9.806_65];
        {
            let mut g = inner.lock().unwrap();
            g.fail_write = false;
            g.fail_step = false;
            g.fail_read = false;
            g.nan_joint_pos = false;
            g.follow_now_us = true;
            g.next_imu = PlantImuState {
                sample_mcu_us: 0,
                read_ok: true,
                quat_wxyz: rec_quat,
                body_rates_rad_s: rec_gyro,
                accel_body_m_s2: rec_accel,
                temp_c: 26.0,
            };
        }
        // Step through next 200 Hz tick (tick 35 -> ms 36) and 250 Hz telemetry tick (ms 36).
        for _ in 0..5 {
            let _ = node.step_1khz(tick_ms * 1_000);
            tick_ms += 1;
        }
        let poll_us = (tick_ms - 1) * 1_000;
        let t_rec = decode_latest_telem(&mut node, poll_us).expect("recovered McuTelemetry");
        assert_eq!(t_rec.quat_wxyz, rec_quat);
        assert_eq!(
            t_rec.imu,
            bbwire::ImuTelemetry::Sample {
                sample_mcu_us: 36_000,
                latest_read_ok: true,
                body_rates_rad_s: rec_gyro,
                accel_body_m_s2: rec_accel,
                temp_c: 26.0,
            }
        );
    }

    // spec: sitl-physics / `VirtualReflexNode` `200 Hz` `JointBus` plant coupling and `JointTelemetry` wire emission
    #[test]
    fn delayed_tx_polls_discard_superseded_joint_telemetry_and_preserve_equal_time_pairs() {
        let biped_cfg = LeggedSupervisorConfig::phonebot_biped_default();
        let (plant, _) = ScriptedJointPlant::new(biped_cfg.joint_mask(), [11_400, 0]);
        let mut node = VirtualReflexNode::with_joint_plant(
            VehicleDomain::Biped,
            RcPolicy::Required,
            biped_cfg,
            Box::new(plant),
        )
        .unwrap();
        let mut tx = Vec::new();
        let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
        let mut emitted: Vec<(&'static str, u64)> = Vec::new();

        // Delayed polls at 1, 4, 8 ms (matching reviewer repro where 8_000 MCU supersedes 6_000 JT),
        // then step to tick 20 (equal-time pair at 20_000? Wait: 200 Hz ticks are 0,5,10,15,20 ->
        // ms 1,6,11,16,21; 250 Hz ticks are 3,7,11,15,19,23 -> ms 4,8,12,16,20,24 -> equal-time pair at ms 16!).
        for ms in 1..=20u64 {
            let now_us = ms * 1_000;
            let _ = node.step_1khz(now_us);
            if matches!(ms, 1 | 4 | 8 | 11 | 16 | 20) {
                tx.clear();
                node.poll_companion_tx(now_us, &mut tx);
                for &b in &tx {
                    if let Some(Ok(frame)) = dec.push_byte(b) {
                        match frame {
                            McuFrame::Telemetry(t) => emitted.push(("mcu", t.uptime_us)),
                            McuFrame::JointTelemetry(jt) => emitted.push(("jt", jt.uptime_us)),
                            _ => {}
                        }
                    }
                }
            }
        }

        // Verify strictly non-decreasing timestamps across ALL emitted Telemetry & JointTelemetry!
        for pair in emitted.windows(2) {
            assert!(
                pair[1].1 >= pair[0].1,
                "out-of-order telemetry emitted: {:?} -> {:?} (full={emitted:?})",
                pair[0],
                pair[1]
            );
        }
        // At 8 ms delayed poll (last sent 4_000): JT 6_000 drains in ascending order before MCU 8_000.
        let pos_jt6 = emitted.iter().position(|x| *x == ("jt", 6_000)).unwrap();
        let pos_mcu8 = emitted.iter().position(|x| *x == ("mcu", 8_000)).unwrap();
        assert!(pos_jt6 < pos_mcu8);
        // At 16 ms equal-time tie: MCU 16_000 drains before JT 16_000.
        let pos_mcu16 = emitted.iter().position(|x| *x == ("mcu", 16_000)).unwrap();
        let pos_jt16 = emitted.iter().position(|x| *x == ("jt", 16_000)).unwrap();
        assert!(pos_mcu16 < pos_jt16);
    }

    // spec: sitl-physics / `VirtualReflexNode` `200 Hz` `JointBus` plant coupling and `JointTelemetry` wire emission
    #[test]
    fn delayed_5_10_20ms_tx_polls_avoid_joint_starvation_preserve_priority_and_clear_on_fault() {
        let biped_cfg = LeggedSupervisorConfig::phonebot_biped_default();
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];

        // 1. Every phase of 1, 4, 5, 10, and 20 ms polls across 0 us, 1 us, and 1_000 us (1-tick)
        //    sample lags keeps McuTelemetry identical to a bare node, delivers strictly monotonic
        //    ascending frames, and bounds joint arrival gaps to <= max(period, 5 ms) + 4 ms.
        for lag_us in [0u64, 1, 1_000] {
            for period in [1u64, 4, 5, 10, 20] {
                for phase in 0..period {
                    let inner = std::sync::Arc::new(std::sync::Mutex::new(FaultableImuPlant::new(
                        biped_cfg.joint_mask(),
                        [11_400, 0],
                    )));
                    let mut node = VirtualReflexNode::with_joint_plant(
                        VehicleDomain::Biped,
                        RcPolicy::Required,
                        biped_cfg,
                        Box::new(SharedFaultablePlant(inner.clone())),
                    )
                    .unwrap();
                    let mut bare =
                        VirtualReflexNode::with_rc_policy(VehicleDomain::Biped, RcPolicy::Required);
                    let mut tx = Vec::new();
                    let mut bare_tx = Vec::new();
                    let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
                    let mut bare_dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
                    let mut emitted: Vec<(&'static str, u64)> = Vec::new();
                    let mut bare_mcu: Vec<u64> = Vec::new();
                    let mut max_jt_age_us = 0u64;

                    for ms in 1..=400u64 {
                        let now_us = ms * 1_000;
                        inner.lock().unwrap().jt_uptime_override = Some(now_us - lag_us);
                        let _ = node.step_1khz(now_us);
                        let _ = bare.step_1khz(now_us);
                        if ms % period == phase {
                            tx.clear();
                            bare_tx.clear();
                            node.poll_companion_tx(now_us, &mut tx);
                            bare.poll_companion_tx(now_us, &mut bare_tx);
                            for &b in &tx {
                                if let Some(Ok(frame)) = dec.push_byte(b) {
                                    match frame {
                                        McuFrame::Telemetry(t) => {
                                            assert_eq!(t.uptime_us % 4_000, 0);
                                            emitted.push(("mcu", t.uptime_us));
                                        }
                                        McuFrame::JointTelemetry(jt) => {
                                            assert_eq!((jt.uptime_us + lag_us - 1_000) % 5_000, 0);
                                            max_jt_age_us =
                                                max_jt_age_us.max(now_us - jt.uptime_us);
                                            emitted.push(("jt", jt.uptime_us));
                                        }
                                        _ => {}
                                    }
                                }
                            }
                            for &b in &bare_tx {
                                if let Some(Ok(McuFrame::Telemetry(t))) = bare_dec.push_byte(b) {
                                    bare_mcu.push(t.uptime_us);
                                }
                            }
                        }
                    }

                    for pair in emitted.windows(2) {
                        assert!(
                            pair[1].1 >= pair[0].1,
                            "lag={lag_us} period={period} phase={phase}: backward jump {:?} -> {:?}",
                            pair[0],
                            pair[1]
                        );
                        if pair[1].1 == pair[0].1 {
                            assert_eq!(
                                (pair[0].0, pair[1].0),
                                ("mcu", "jt"),
                                "lag={lag_us} period={period} phase={phase}: tie must emit MCU first"
                            );
                        }
                    }
                    let mcu_times: Vec<u64> = emitted
                        .iter()
                        .filter(|(k, _)| *k == "mcu")
                        .map(|(_, t)| *t)
                        .collect();
                    assert_eq!(
                        mcu_times, bare_mcu,
                        "lag={lag_us} period={period} phase={phase}: McuTelemetry stream diverged from base"
                    );
                    let jt_times: Vec<u64> = emitted
                        .iter()
                        .filter(|(k, _)| *k == "jt")
                        .map(|(_, t)| *t)
                        .collect();
                    let min_expected_jt = (400 / period.max(5)).saturating_sub(2) as usize;
                    assert!(
                        jt_times.len() >= min_expected_jt,
                        "lag={lag_us} period={period} phase={phase}: JointTelemetry starved ({} < {min_expected_jt})",
                        jt_times.len()
                    );
                    let max_jt_gap = jt_times.windows(2).map(|w| w[1] - w[0]).max().unwrap_or(0);
                    let bound_gap_us = period.max(5) * 1_000 + 4_000;
                    assert!(
                        max_jt_gap <= bound_gap_us,
                        "lag={lag_us} period={period} phase={phase}: JT gap {max_jt_gap} us > {bound_gap_us} us"
                    );
                    assert!(
                        max_jt_age_us <= 29_000,
                        "lag={lag_us} period={period} phase={phase}: JT age {max_jt_age_us} us > 29 ms"
                    );
                }
            }
        }

        // 2. Under ms.is_multiple_of(5) with 1 us lag (reviewer 3b repro), Pong drains first,
        //    then JointTelemetry(15_999) drains before McuTelemetry(20_000) in ascending order.
        {
            let inner = std::sync::Arc::new(std::sync::Mutex::new(FaultableImuPlant::new(
                biped_cfg.joint_mask(),
                [11_400, 0],
            )));
            let mut node = VirtualReflexNode::with_joint_plant(
                VehicleDomain::Biped,
                RcPolicy::Required,
                biped_cfg,
                Box::new(SharedFaultablePlant(inner.clone())),
            )
            .unwrap();
            let mut tx = Vec::new();
            let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
            for ms in 1..=20u64 {
                let now_us = ms * 1_000;
                inner.lock().unwrap().jt_uptime_override = Some(now_us - 1);
                if ms == 20 {
                    let ping = CompanionFrame::Ping(PingFrame {
                        ping_seq: 9,
                        t1_companion_tx_us: now_us,
                    });
                    node.feed_companion_bytes(
                        now_us,
                        encode_companion_frame(&ping, &mut wire_buf).unwrap(),
                    );
                }
                let _ = node.step_1khz(now_us);
                if ms == 20 {
                    assert_eq!(
                        node.pending_joint_telemetry().map(|j| j.uptime_us),
                        Some(15_999)
                    );
                }
                if ms.is_multiple_of(5) {
                    tx.clear();
                    node.poll_companion_tx(now_us, &mut tx);
                    if ms == 20 {
                        let mut frames = Vec::new();
                        for &b in &tx {
                            if let Some(Ok(f)) = dec.push_byte(b) {
                                match f {
                                    McuFrame::Pong(_) => frames.push(("pong", 0)),
                                    McuFrame::Hello(_) => frames.push(("hello", 0)),
                                    McuFrame::ParamSnapshot(_) => frames.push(("param", 0)),
                                    McuFrame::Telemetry(t) => frames.push(("mcu", t.uptime_us)),
                                    McuFrame::JointTelemetry(jt) => {
                                        frames.push(("jt", jt.uptime_us))
                                    }
                                }
                            }
                        }
                        assert_eq!(frames, vec![("pong", 0), ("jt", 15_999), ("mcu", 20_000)]);
                    }
                }
            }
        }

        // 3. Equal-time tie vs ascending order checks on single delayed polls:
        //    - Unpolled through ms=16 emits MCU(16_000) then JT(16_000).
        //    - Unpolled through ms=22 emits MCU(20_000) then JT(21_000).
        //    - Unpolled through ms=20 emits JT(16_000) then MCU(20_000).
        for (stop_ms, expected) in [
            (16u64, vec![("mcu", 16_000), ("jt", 16_000)]),
            (20u64, vec![("jt", 16_000), ("mcu", 20_000)]),
            (22u64, vec![("mcu", 20_000), ("jt", 21_000)]),
        ] {
            let (plant, _) = ScriptedJointPlant::new(biped_cfg.joint_mask(), [11_400, 0]);
            let mut node = VirtualReflexNode::with_joint_plant(
                VehicleDomain::Biped,
                RcPolicy::Required,
                biped_cfg,
                Box::new(plant),
            )
            .unwrap();
            for ms in 1..=stop_ms {
                let _ = node.step_1khz(ms * 1_000);
            }
            let mut tx = Vec::new();
            let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
            node.poll_companion_tx(stop_ms * 1_000, &mut tx);
            let mut got = Vec::new();
            for &b in &tx {
                if let Some(Ok(frame)) = dec.push_byte(b) {
                    match frame {
                        McuFrame::Telemetry(t) => got.push(("mcu", t.uptime_us)),
                        McuFrame::JointTelemetry(jt) => got.push(("jt", jt.uptime_us)),
                        _ => {}
                    }
                }
            }
            assert_eq!(got, expected, "stop_ms={stop_ms}");
        }

        // 4. Per-tick polling preserves exact 250 Hz McuTelemetry and 200 Hz JointTelemetry cadence.
        {
            let (plant, _) = ScriptedJointPlant::new(biped_cfg.joint_mask(), [11_400, 0]);
            let mut node = VirtualReflexNode::with_joint_plant(
                VehicleDomain::Biped,
                RcPolicy::Required,
                biped_cfg,
                Box::new(plant),
            )
            .unwrap();
            let mut tx = Vec::new();
            let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
            let mut mcu_count = 0u32;
            let mut jt_count = 0u32;
            for ms in 1..=100u64 {
                let now_us = ms * 1_000;
                let _ = node.step_1khz(now_us);
                tx.clear();
                node.poll_companion_tx(now_us, &mut tx);
                for &b in &tx {
                    if let Some(Ok(frame)) = dec.push_byte(b) {
                        match frame {
                            McuFrame::Telemetry(_) => mcu_count += 1,
                            McuFrame::JointTelemetry(_) => jt_count += 1,
                            _ => {}
                        }
                    }
                }
            }
            assert_eq!(mcu_count, 25);
            assert_eq!(jt_count, 20);
        }

        // 5. Plant fault at ms=21 clears pending JointTelemetry so no pre-fault snapshot leaks.
        {
            let inner = std::sync::Arc::new(std::sync::Mutex::new(FaultableImuPlant::new(
                biped_cfg.joint_mask(),
                [11_400, 0],
            )));
            let mut node = VirtualReflexNode::with_joint_plant(
                VehicleDomain::Biped,
                RcPolicy::Required,
                biped_cfg,
                Box::new(SharedFaultablePlant(inner.clone())),
            )
            .unwrap();
            for ms in 1..=20u64 {
                let _ = node.step_1khz(ms * 1_000);
            }
            assert_eq!(
                node.pending_joint_telemetry().map(|j| j.uptime_us),
                Some(16_000)
            );
            inner.lock().unwrap().fail_step = true;
            let _ = node.step_1khz(21_000);
            assert!(node.pending_joint_telemetry().is_none());
            let mut tx = Vec::new();
            let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
            node.poll_companion_tx(21_000, &mut tx);
            for &b in &tx {
                if let Some(Ok(McuFrame::JointTelemetry(jt))) = dec.push_byte(b) {
                    panic!("faulted plant must not emit pre-fault JointTelemetry: {jt:?}");
                }
            }
        }
    }

    // spec: sitl-physics / `VirtualReflexNode` `200 Hz` `JointBus` plant coupling and `JointTelemetry` wire emission
    #[test]
    fn joint_plant_rejects_future_and_rolled_back_joint_uptime_without_poisoning_watermarks() {
        use bbcore::LeggedPosturePhase;
        use bbwire::{ArmRequestFrame, LeggedJointTargets};

        let biped_cfg = LeggedSupervisorConfig::phonebot_biped_default();
        let drain_frames = |node: &mut VirtualReflexNode, now_us: u64| {
            let mut tx = Vec::new();
            let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
            let mut frames = Vec::new();
            node.poll_companion_tx(now_us, &mut tx);
            for &b in &tx {
                if let Some(Ok(frame)) = dec.push_byte(b) {
                    match frame {
                        McuFrame::Telemetry(t) => frames.push(("mcu", t.uptime_us)),
                        McuFrame::JointTelemetry(jt) => frames.push(("jt", jt.uptime_us)),
                        _ => {}
                    }
                }
            }
            frames
        };

        // 1. Future jt.uptime_us = 1_006_000 at 6 ms fails closed (RL-Q4) without poisoning
        //    watermarks; 8 ms McuTelemetry and 11 ms valid JointTelemetry both deliver cleanly.
        {
            let inner = std::sync::Arc::new(std::sync::Mutex::new(FaultableImuPlant::new(
                biped_cfg.joint_mask(),
                [11_400, 0],
            )));
            let mut node = VirtualReflexNode::with_joint_plant(
                VehicleDomain::Biped,
                RcPolicy::Required,
                biped_cfg,
                Box::new(SharedFaultablePlant(inner.clone())),
            )
            .unwrap();
            let mut emitted = Vec::new();
            for ms in 1..=11u64 {
                inner.lock().unwrap().jt_uptime_override = (ms == 6).then_some(1_006_000);
                let _ = node.step_1khz(ms * 1_000);
                if ms == 6 {
                    assert!(node.pending_joint_telemetry().is_none());
                    assert_eq!(*node.joint_telemetry(), JointBusTelemetry::empty());
                }
                emitted.extend(drain_frames(&mut node, ms * 1_000));
            }
            assert_eq!(
                emitted,
                vec![
                    ("jt", 1_000),
                    ("mcu", 4_000),
                    ("mcu", 8_000),
                    ("jt", 11_000),
                ]
            );
        }

        // 2. Own-stream rollback below last_valid_jt_uptime_us (999 < 1_000 at 6 ms) fails closed
        //    (RL-Q4) and recovers cleanly at 11 ms.
        {
            let inner = std::sync::Arc::new(std::sync::Mutex::new(FaultableImuPlant::new(
                biped_cfg.joint_mask(),
                [11_400, 0],
            )));
            let mut node = VirtualReflexNode::with_joint_plant(
                VehicleDomain::Biped,
                RcPolicy::Required,
                biped_cfg,
                Box::new(SharedFaultablePlant(inner.clone())),
            )
            .unwrap();
            for ms in 1..=5u64 {
                let _ = node.step_1khz(ms * 1_000);
            }
            inner.lock().unwrap().jt_uptime_override = Some(999);
            let _ = node.step_1khz(6_000);
            assert!(node.pending_joint_telemetry().is_none());
            assert_eq!(*node.joint_telemetry(), JointBusTelemetry::empty());
            inner.lock().unwrap().jt_uptime_override = None;
            for ms in 7..=11u64 {
                let _ = node.step_1khz(ms * 1_000);
            }
            let emitted = drain_frames(&mut node, 11_000);
            assert!(emitted.contains(&("jt", 11_000)));
        }

        // 3. Reviewer 3a probe: identical armed optional-RC Biped histories (ArmedIdle and
        //    CompanionActive) with a valid 2 ms lagged sample (519 ms at 521 ms after 516 ms
        //    prior joint and 520 ms sent MCU) produce IDENTICAL armed state, posture, VBUS, and
        //    IMU fault count whether TX is polled per-tick, late, or never; only the wire skips
        //    the stale 519 ms joint frame when 520 ms was already transmitted.
        #[derive(Clone, Copy)]
        enum TxSchedule {
            PerTick,
            DeferredAfterArm,
            NeverAfterArm,
        }
        for active_mode in [false, true] {
            let mut outcomes = Vec::new();
            for sched in [
                TxSchedule::PerTick,
                TxSchedule::DeferredAfterArm,
                TxSchedule::NeverAfterArm,
            ] {
                let inner = std::sync::Arc::new(std::sync::Mutex::new(FaultableImuPlant::new(
                    biped_cfg.joint_mask(),
                    [11_400, 0],
                )));
                let mut node = VirtualReflexNode::with_joint_plant(
                    VehicleDomain::Biped,
                    RcPolicy::Optional,
                    biped_cfg,
                    Box::new(SharedFaultablePlant(inner.clone())),
                )
                .unwrap();
                let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
                let nonce = node.wire_trunk().session_nonce();
                let mut pong_t3 = 0u64;
                let mut emitted_after_513 = Vec::new();

                for ms in 1..=526u64 {
                    let now_us = ms * 1_000;
                    if ms == 510 {
                        let ping = CompanionFrame::Ping(PingFrame {
                            ping_seq: 11,
                            t1_companion_tx_us: now_us,
                        });
                        node.feed_companion_bytes(
                            now_us,
                            encode_companion_frame(&ping, &mut wire).unwrap(),
                        );
                    } else if ms == 511 {
                        let dis = CompanionFrame::Command(CompanionCommand {
                            seq: 1,
                            mcu_session_nonce: nonce,
                            producer_mcu_us: now_us,
                            source_age_us: 0,
                            mode: CompanionMode::Disarmed,
                        });
                        node.feed_companion_bytes(
                            now_us,
                            encode_companion_frame(&dis, &mut wire).unwrap(),
                        );
                    } else if ms == 512 {
                        let perch = CompanionFrame::Command(CompanionCommand {
                            seq: 2,
                            mcu_session_nonce: nonce,
                            producer_mcu_us: now_us,
                            source_age_us: 0,
                            mode: CompanionMode::BellyFlopPerch,
                        });
                        node.feed_companion_bytes(
                            now_us,
                            encode_companion_frame(&perch, &mut wire).unwrap(),
                        );
                    } else if ms == 513 {
                        let arm = CompanionFrame::ArmRequest(ArmRequestFrame {
                            seq: 1,
                            mcu_session_nonce: nonce,
                            timestamp_us: now_us,
                            sync_ping_seq: 11,
                            sync_t3_mcu_us: pong_t3,
                        });
                        node.feed_companion_bytes(
                            now_us,
                            encode_companion_frame(&arm, &mut wire).unwrap(),
                        );
                    } else if active_mode && ms == 515 {
                        let targets = LeggedJointTargets::from_physical(
                            biped_cfg.joint_mask(),
                            &[0.0; MAX_JOINTS],
                            &[0.0; MAX_JOINTS],
                            &[0.0; MAX_JOINTS],
                            &[1.0; MAX_JOINTS],
                            &[1.0; MAX_JOINTS],
                        )
                        .unwrap();
                        let cmd = CompanionFrame::Command(CompanionCommand {
                            seq: 3,
                            mcu_session_nonce: nonce,
                            producer_mcu_us: now_us,
                            source_age_us: 0,
                            mode: CompanionMode::LeggedJointTargets(targets),
                        });
                        node.feed_companion_bytes(
                            now_us,
                            encode_companion_frame(&cmd, &mut wire).unwrap(),
                        );
                    }

                    // At ms=521 (200 Hz tick 520), return valid 519_000 us sample (2 ms lag, +3 ms
                    // ahead of prior 516_000 us sample, 11_400 mV, stationary joints, current IMU).
                    inner.lock().unwrap().jt_uptime_override = (ms == 521).then_some(519_000);
                    let _ = node.step_1khz(now_us);

                    if ms == 510 {
                        let mut tx = Vec::new();
                        let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
                        node.poll_companion_tx(now_us, &mut tx);
                        for &b in &tx {
                            if let Some(Ok(McuFrame::Pong(p))) = dec.push_byte(b) {
                                pong_t3 = p.t3_mcu_tx_us;
                            }
                        }
                    } else if ms > 513 {
                        let do_poll = match sched {
                            TxSchedule::PerTick => true,
                            TxSchedule::DeferredAfterArm => ms == 526,
                            TxSchedule::NeverAfterArm => false,
                        };
                        if do_poll {
                            emitted_after_513.extend(drain_frames(&mut node, now_us));
                        }
                    }

                    if ms == 522 {
                        let lo = node.last_legged_output().unwrap();
                        let expected_phase = if active_mode {
                            LeggedPosturePhase::CompanionActive
                        } else {
                            LeggedPosturePhase::ArmedIdle
                        };
                        assert!(node.mux().is_armed());
                        assert_eq!(lo.phase, expected_phase);
                        assert!(!lo.vbus_cutoff_latched);
                        assert_eq!(node.joint_telemetry().vbus_mv, [11_400, 0]);
                        assert_eq!(node.joint_telemetry().uptime_us, 519_000);
                        assert_eq!(node.imu_fault_count, 0);
                        outcomes.push((
                            node.mux().is_armed(),
                            lo.phase,
                            lo.vbus_cutoff_latched,
                            node.joint_telemetry().vbus_mv,
                            node.imu_fault_count,
                        ));
                    }
                }

                if matches!(sched, TxSchedule::PerTick) {
                    for pair in emitted_after_513.windows(2) {
                        assert!(pair[1].1 >= pair[0].1);
                    }
                    assert!(!emitted_after_513.contains(&("jt", 519_000)));
                    assert!(emitted_after_513.contains(&("jt", 526_000)));
                }
            }
            assert_eq!(outcomes[0], outcomes[1]);
            assert_eq!(outcomes[1], outcomes[2]);
        }

        // 4. Exact equal-timestamp boundaries:
        //    - jt.uptime_us == prev (1_000 at 6 ms) is accepted by own-stream >=.
        //    - jt.uptime_us == last_emitted (4_000 at 6 ms after MCU 4_000 sent at 4 ms) is
        //      emitted on the wire by >= (not dropped as strictly older).
        {
            let inner = std::sync::Arc::new(std::sync::Mutex::new(FaultableImuPlant::new(
                biped_cfg.joint_mask(),
                [11_400, 0],
            )));
            let mut node = VirtualReflexNode::with_joint_plant(
                VehicleDomain::Biped,
                RcPolicy::Required,
                biped_cfg,
                Box::new(SharedFaultablePlant(inner.clone())),
            )
            .unwrap();
            let _ = node.step_1khz(1_000);
            assert_eq!(drain_frames(&mut node, 1_000), vec![("jt", 1_000)]);
            for ms in 2..=5u64 {
                let _ = node.step_1khz(ms * 1_000);
            }
            // No poll at 4 ms -> last_emitted = 1_000, prev = 1_000, pending_telemetry = MCU(4).
            inner.lock().unwrap().jt_uptime_override = Some(1_000);
            let _ = node.step_1khz(6_000);
            assert_eq!(node.joint_telemetry().uptime_us, 1_000);
            assert_eq!(
                drain_frames(&mut node, 6_000),
                vec![("jt", 1_000), ("mcu", 4_000)]
            );
            // Now last_emitted = 4_000. At ms=11, jt.uptime_us == 4_000 (equal to last_emitted,
            // strictly older than pending MCU 8_000) is accepted AND emitted before MCU 8_000!
            for ms in 7..=10u64 {
                let _ = node.step_1khz(ms * 1_000);
            }
            inner.lock().unwrap().jt_uptime_override = Some(4_000);
            let _ = node.step_1khz(11_000);
            assert_eq!(
                drain_frames(&mut node, 11_000),
                vec![("jt", 4_000), ("mcu", 8_000)]
            );
        }
    }

    // spec: sitl-physics / VirtualReflexNode active ParamBlock snapshot and arm_blockers emission
    #[test]
    fn virtual_reflex_node_emits_active_param_snapshot_and_live_arm_blockers_across_domains_and_failure_fixture()
     {
        use bbwire::{McuFrame, McuFrameDecoder, ParamLoadStatus};

        let expected_gains: [f32; 20] = [
            bbcore::QUAD_HOVER_THROTTLE_NORM,
            bbcore::QUAD_DESCENT_THROTTLE_NORM,
            bbcore::QUAD_DESCENT_MAX_THROTTLE_NORM,
            bbcore::QUAD_MAX_TILT_RAD,
            bbcore::QUAD_MAX_YAW_RATE_RAD_S,
            bbcore::DomainGains::SEED_DEFAULTS.quad_vel_xy_kp,
            bbcore::DomainGains::SEED_DEFAULTS.quad_vel_z_kp,
            bbcore::DomainGains::SEED_DEFAULTS.quad_att_kp,
            bbcore::DomainGains::SEED_DEFAULTS.quad_rate_rp_kp,
            bbcore::DomainGains::SEED_DEFAULTS.quad_rate_yaw_kp,
            bbcore::ROVER_MAX_SPEED_M_S,
            bbcore::ROVER_MAX_YAW_RATE_RAD_S,
            bbcore::DomainGains::SEED_DEFAULTS.rover_speed_kp,
            bbcore::DomainGains::SEED_DEFAULTS.rover_yaw_rate_kp,
            bbcore::ROVER_COURSE_KP,
            bbcore::BOAT_MAX_SURGE_M_S,
            bbcore::BOAT_MAX_YAW_RATE_RAD_S,
            bbcore::DomainGains::SEED_DEFAULTS.boat_surge_kp,
            bbcore::DomainGains::SEED_DEFAULTS.boat_yaw_rate_kp,
            bbcore::BOAT_LAT_TRIM_KP,
        ];

        // 1. All 5 domains across Required and Optional emit Hello -> ParamSnapshot (matching
        //    actual ParamBlock / DomainGains) and repeat at 1 Hz with Hello, plus live arm_blockers.
        for (domain, expected_dom_id, expected_pwm_hz, expected_baud_raw) in [
            (VehicleDomain::Quadcopter, 0u8, 400u16, 0u8),
            (VehicleDomain::Rover, 1, 50, 0),
            (VehicleDomain::SurfaceBoat, 2, 50, 0),
            (VehicleDomain::Biped, 3, 400, 1),
            (VehicleDomain::Quadruped, 4, 400, 1),
        ] {
            for rc_policy in [RcPolicy::Required, RcPolicy::Optional] {
                let mut node = VirtualReflexNode::with_physics_and_rc_policy(
                    domain,
                    rc_policy,
                    SitlConfig::default(),
                );
                let mut dec = McuFrameDecoder::<{ bbwire::MAX_COBS_BODY_LEN }>::new();
                let mut tx = Vec::new();
                let mut saw_hello = false;
                let mut snapshots = Vec::new();
                let mut latest_telem = None;

                // Step 1_005 ms (covers boot Hello + 1 Hz Hello repeat and 500 ms stationary dwell).
                for ms in 1..=1_005u64 {
                    let now_us = ms * 1_000;
                    let _ = node.step_1khz(now_us);
                    tx.clear();
                    node.poll_companion_tx(now_us, &mut tx);
                    for &b in &tx {
                        if let Some(Ok(frame)) = dec.push_byte(b) {
                            match frame {
                                McuFrame::Hello(h) => {
                                    assert_eq!(h.session_nonce, node.wire_trunk().session_nonce());
                                    saw_hello = true;
                                }
                                McuFrame::ParamSnapshot(snap) => {
                                    assert!(saw_hello, "ParamSnapshot must always follow Hello");
                                    snapshots.push((ms, snap));
                                }
                                McuFrame::Telemetry(t) => {
                                    latest_telem = Some(t);
                                }
                                _ => {}
                            }
                        }
                    }
                }

                assert_eq!(
                    snapshots.len(),
                    2,
                    "{domain:?}/{rc_policy:?}: boot + 1 Hz repeat"
                );
                let (_, snap) = snapshots[0];
                assert_eq!(snap.session_nonce, node.wire_trunk().session_nonce());
                assert_eq!(snap.param_status, ParamLoadStatus::Loaded);
                assert_eq!(snap.generation, 1);
                let v = snap
                    .values
                    .expect("Loaded VirtualReflexNode must report values");
                assert_eq!(v.imu_rotation, 0);
                assert_eq!(v.vehicle_domain, expected_dom_id);
                assert_eq!(v.actuator_pwm_hz, expected_pwm_hz);
                assert_eq!(v.rc_receiver_mode, 2); // CrsfFullDuplex
                assert_eq!(v.rc_policy, rc_policy.to_raw());
                assert_eq!(v.trunk_baud, expected_baud_raw);
                assert_eq!(v.gains, expected_gains);

                let t = latest_telem.expect("250 Hz McuTelemetry must emit");
                assert_eq!(t.param_status, ParamLoadStatus::Loaded);
                assert_eq!(t.domain, Some(domain));
                assert!(!t.armed);
                // After 1_005 ms quiet physics dwell, vehicle is stationary; check expected blocker bits.
                let expected_blockers = match rc_policy {
                    RcPolicy::Required => bbwire::ARM_BLOCKER_RC_LINK_LOST,
                    RcPolicy::Optional => {
                        bbwire::ARM_BLOCKER_MISSING_PRIOR_COMPANION_DISARM
                            | bbwire::ARM_BLOCKER_COMPANION_SETPOINT_NOT_NEUTRAL
                    }
                };
                assert_eq!(t.arm_blockers, expected_blockers);
            }
        }

        // 2. Armed VirtualReflexNode clears arm_blockers to 0.
        {
            let mut node =
                VirtualReflexNode::with_physics(VehicleDomain::Rover, SitlConfig::default());
            let mut crsf_buf = [0u8; CRSF_MAX_PACKET_LEN];
            let mut dec = McuFrameDecoder::<{ bbwire::MAX_COBS_BODY_LEN }>::new();
            let mut tx = Vec::new();
            // Feed clean low RC + override, then raise arm switch -> armed!
            for ms in 1..=20u64 {
                let now_us = ms * 1_000;
                let arm = ms >= 10;
                node.feed_rc_bytes(
                    now_us,
                    &rc_with_stats(992, 992, 992, 992, arm, true, &mut crsf_buf),
                );
                let _ = node.step_1khz(now_us);
                tx.clear();
                node.poll_companion_tx(now_us, &mut tx);
            }
            let mut last_t = None;
            for &b in &tx {
                if let Some(Ok(McuFrame::Telemetry(t))) = dec.push_byte(b) {
                    last_t = Some(t);
                }
            }
            let t = last_t.expect("telemetry at 20 ms");
            assert!(t.armed);
            assert_eq!(t.arm_blockers, 0);
        }

        // 3. Test-only failure fixture (CorruptUnrecovered): values: None and PARAMS_NOT_LOADED.
        {
            let corrupt_boot = BootParamState {
                active_params: ParamBlock::default(),
                actuator_config: bbcore::ActuatorConfig::all_zero_safe(),
                status: BootParamStatus::CorruptUnrecovered,
            };
            let mut node =
                VirtualReflexNode::from_boot_params_inner(VehicleDomain::Quadcopter, corrupt_boot);
            let mut dec = McuFrameDecoder::<{ bbwire::MAX_COBS_BODY_LEN }>::new();
            let mut tx = Vec::new();
            let mut saw_snap = None;
            let mut saw_telem = None;
            for ms in 1..=4u64 {
                let now_us = ms * 1_000;
                let _ = node.step_1khz(now_us);
                tx.clear();
                node.poll_companion_tx(now_us, &mut tx);
                for &b in &tx {
                    if let Some(Ok(frame)) = dec.push_byte(b) {
                        match frame {
                            McuFrame::ParamSnapshot(s) => saw_snap = Some(s),
                            McuFrame::Telemetry(t) => saw_telem = Some(t),
                            _ => {}
                        }
                    }
                }
            }
            let snap = saw_snap.expect("CorruptUnrecovered ParamSnapshot must emit");
            assert_eq!(snap.param_status, ParamLoadStatus::CorruptUnrecovered);
            assert_eq!(snap.generation, 0);
            assert_eq!(snap.values, None);
            let t = saw_telem.expect("CorruptUnrecovered McuTelemetry must emit");
            assert_eq!(t.param_status, ParamLoadStatus::CorruptUnrecovered);
            assert_eq!(t.domain, None);
            assert_eq!(
                t.arm_blockers,
                bbwire::ARM_BLOCKER_PARAMS_NOT_LOADED | bbwire::ARM_BLOCKER_VEHICLE_NOT_STATIONARY
            );
        }
    }

    // spec: sitl-physics / VirtualReflexNode active ParamBlock snapshot and arm_blockers emission
    #[test]
    fn virtual_reflex_node_reconciles_param_snapshot_across_mux_rc_policy_and_domain_mutations() {
        use bbwire::{McuFrame, McuFrameDecoder};

        let drain_frames =
            |node: &mut VirtualReflexNode,
             tx_us: u64,
             dec: &mut McuFrameDecoder<MAX_COBS_BODY_LEN>| {
                let mut tx = Vec::new();
                node.poll_companion_tx(tx_us, &mut tx);
                let mut out = Vec::new();
                for &b in &tx {
                    if let Some(Ok(frame)) = dec.push_byte(b) {
                        out.push(frame);
                    }
                }
                out
            };

        // 1. Pre-first-tick mux_mut().set_rc_policy(Optional) on Rover: both initial (4 ms) and
        //    1 Hz periodic resend (1_004 ms) ParamSnapshots report Optional (1) matching blockers.
        {
            let mut node =
                VirtualReflexNode::with_physics(VehicleDomain::Rover, SitlConfig::default());
            node.mux_mut().set_rc_policy(RcPolicy::Optional);
            let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
            let mut snaps = Vec::new();
            let mut latest_telem = None;
            for ms in 1..=1_004u64 {
                let now_us = ms * 1_000;
                let _ = node.step_1khz(now_us);
                for frame in drain_frames(&mut node, now_us, &mut dec) {
                    match frame {
                        McuFrame::ParamSnapshot(s) => snaps.push((ms, s)),
                        McuFrame::Telemetry(t) => latest_telem = Some(t),
                        _ => {}
                    }
                }
            }
            assert_eq!(snaps.len(), 2, "boot + 1 Hz periodic resend");
            for (ms, snap) in &snaps {
                let v = snap.values.expect("Loaded snapshot");
                assert_eq!(v.vehicle_domain, 1, "ms={ms}: Rover");
                assert_eq!(v.actuator_pwm_hz, 50, "ms={ms}: Rover 50 Hz");
                assert_eq!(v.trunk_baud, 0, "ms={ms}: Standard921k6");
                assert_eq!(
                    v.rc_policy,
                    RcPolicy::Optional.to_raw(),
                    "ms={ms}: Optional"
                );
            }
            let t = latest_telem.expect("250 Hz telemetry");
            assert_eq!(t.domain, Some(VehicleDomain::Rover));
            assert_eq!(
                t.arm_blockers,
                bbwire::ARM_BLOCKER_MISSING_PRIOR_COMPANION_DISARM
                    | bbwire::ARM_BLOCKER_COMPANION_SETPOINT_NOT_NEUTRAL
            );
        }

        // 2. Mid-run set_domain(Quadcopter) + set_rc_policy(Optional) + set_domain(Biped) reconcile
        //    domain-dependent fields (actuator_pwm_hz, trunk_baud), immediately queue changed
        //    snapshots, agree with McuTelemetry.domain, and persist across 1 Hz periodic resends.
        {
            let mut node =
                VirtualReflexNode::with_physics(VehicleDomain::Rover, SitlConfig::default());
            let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
            let mut initial_snap = None;
            let mut initial_telem = None;
            for ms in 1..=4u64 {
                let now_us = ms * 1_000;
                let _ = node.step_1khz(now_us);
                for frame in drain_frames(&mut node, now_us, &mut dec) {
                    match frame {
                        McuFrame::ParamSnapshot(s) => initial_snap = Some(s),
                        McuFrame::Telemetry(t) => initial_telem = Some(t),
                        _ => {}
                    }
                }
            }
            let v0 = initial_snap
                .expect("initial Rover snapshot")
                .values
                .unwrap();
            assert_eq!(v0.vehicle_domain, 1);
            assert_eq!(v0.actuator_pwm_hz, 50);
            assert_eq!(v0.trunk_baud, 0);
            assert_eq!(v0.rc_policy, RcPolicy::Required.to_raw());
            assert_eq!(initial_telem.unwrap().domain, Some(VehicleDomain::Rover));

            // Switch to Quadcopter + Optional before the next telemetry tick.
            node.mux_mut().set_domain(VehicleDomain::Quadcopter);
            node.mux_mut().set_rc_policy(RcPolicy::Optional);
            let mut quad_snaps = Vec::new();
            let mut quad_telem = None;
            for ms in 5..=1_004u64 {
                let now_us = ms * 1_000;
                let _ = node.step_1khz(now_us);
                for frame in drain_frames(&mut node, now_us, &mut dec) {
                    match frame {
                        McuFrame::ParamSnapshot(s) => quad_snaps.push((ms, s)),
                        McuFrame::Telemetry(t) => quad_telem = Some(t),
                        _ => {}
                    }
                }
            }
            assert_eq!(
                quad_snaps.len(),
                2,
                "immediate change send + 1 Hz periodic resend"
            );
            assert_eq!(quad_snaps[0].0, 5, "queued immediately on mutation");
            for (ms, snap) in &quad_snaps {
                let v = snap.values.unwrap();
                assert_eq!(v.vehicle_domain, 0, "ms={ms}: Quadcopter");
                assert_eq!(v.actuator_pwm_hz, 400, "ms={ms}: Quad 400 Hz");
                assert_eq!(v.trunk_baud, 0, "ms={ms}: Standard921k6");
                assert_eq!(
                    v.rc_policy,
                    RcPolicy::Optional.to_raw(),
                    "ms={ms}: Optional"
                );
            }
            assert_eq!(quad_telem.unwrap().domain, Some(VehicleDomain::Quadcopter));

            // Switch to Biped: trunk_baud updates to HighSpeed3M (1) and persists on resend.
            node.mux_mut().set_domain(VehicleDomain::Biped);
            let mut biped_snaps = Vec::new();
            let mut biped_telem = None;
            for ms in 1_005..=2_004u64 {
                let now_us = ms * 1_000;
                let _ = node.step_1khz(now_us);
                for frame in drain_frames(&mut node, now_us, &mut dec) {
                    match frame {
                        McuFrame::ParamSnapshot(s) => biped_snaps.push((ms, s)),
                        McuFrame::Telemetry(t) => biped_telem = Some(t),
                        _ => {}
                    }
                }
            }
            assert_eq!(biped_snaps.len(), 2);
            assert_eq!(biped_snaps[0].0, 1_005);
            for (ms, snap) in &biped_snaps {
                let v = snap.values.unwrap();
                assert_eq!(v.vehicle_domain, 3, "ms={ms}: Biped");
                assert_eq!(v.actuator_pwm_hz, 400, "ms={ms}: Biped 400 Hz");
                assert_eq!(v.trunk_baud, 1, "ms={ms}: HighSpeed3M");
                assert_eq!(
                    v.rc_policy,
                    RcPolicy::Optional.to_raw(),
                    "ms={ms}: Optional"
                );
            }
            assert_eq!(biped_telem.unwrap().domain, Some(VehicleDomain::Biped));
        }
    }

    // spec: sitl-physics / VirtualReflexNode active ParamBlock snapshot and arm_blockers emission
    #[test]
    fn virtual_reflex_node_updates_arm_blockers_on_coincident_tick_plant_motion_failure_and_recovery()
     {
        use bbwire::{McuFrame, McuFrameDecoder};

        let biped_cfg = LeggedSupervisorConfig::phonebot_biped_default();
        let drain_step_frames =
            |node: &mut VirtualReflexNode,
             now_us: u64,
             dec: &mut McuFrameDecoder<MAX_COBS_BODY_LEN>| {
                let mut tx = Vec::new();
                node.poll_companion_tx(now_us, &mut tx);
                let mut telem = None;
                let mut jt = None;
                for &b in &tx {
                    if let Some(Ok(frame)) = dec.push_byte(b) {
                        match frame {
                            McuFrame::Telemetry(t) => telem = Some(t),
                            McuFrame::JointTelemetry(j) => jt = Some(j),
                            _ => {}
                        }
                    }
                }
                (telem, jt)
            };

        // 1. Legged Biped coupled to 200 Hz JointPlant across both Optional and Required policies:
        //    coincident 200 Hz plant + 250 Hz telemetry ticks (ms = 516, 536, 556, 1076, 1096;
        //    0-based tick 515 % 5 == 0 and (515 + 1) % 4 == 0).
        for rc_policy in [RcPolicy::Optional, RcPolicy::Required] {
            let inner = std::sync::Arc::new(std::sync::Mutex::new(FaultableImuPlant::new(
                biped_cfg.joint_mask(),
                [11_400, 0],
            )));
            let mut node = VirtualReflexNode::with_joint_plant(
                VehicleDomain::Biped,
                rc_policy,
                biped_cfg,
                Box::new(SharedFaultablePlant(inner.clone())),
            )
            .unwrap();
            let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
            let mut cmd_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut rc_buf = [0u8; CRSF_MAX_PACKET_LEN];
            let mut seq = 1u32;

            let feed_ready_inputs =
                |node: &mut VirtualReflexNode,
                 now_us: u64,
                 seq: &mut u32,
                 cmd_buf: &mut [u8; MAX_WIRE_FRAME_LEN],
                 rc_buf: &mut [u8; CRSF_MAX_PACKET_LEN]| {
                    match rc_policy {
                        RcPolicy::Optional => {
                            let mode = if now_us == 510_000 {
                                CompanionMode::Disarmed
                            } else {
                                CompanionMode::HoldPosition
                            };
                            if now_us == 510_000
                                || now_us == 511_000
                                || (now_us > 511_000 && now_us.is_multiple_of(20_000))
                            {
                                let cmd = CompanionCommand {
                                    seq: *seq,
                                    mcu_session_nonce: node.wire_trunk().session_nonce(),
                                    producer_mcu_us: now_us,
                                    source_age_us: 0,
                                    mode,
                                };
                                *seq += 1;
                                let wire =
                                    encode_companion_frame(&CompanionFrame::Command(cmd), cmd_buf)
                                        .unwrap();
                                node.feed_companion_bytes(now_us, wire);
                            }
                        }
                        RcPolicy::Required => {
                            if now_us.is_multiple_of(20_000) {
                                node.feed_rc_bytes(
                                    now_us,
                                    &rc_with_stats(992, 992, 992, 992, false, true, rc_buf),
                                );
                            }
                        }
                    }
                };

            let ready_blockers = match rc_policy {
                RcPolicy::Optional => 0,
                RcPolicy::Required => bbwire::ARM_BLOCKER_RC_ARM_SWITCH_LOW,
            };

            // Step 1..=512 ms to complete 500 ms stationary dwell + ready inputs.
            let mut last_t = None;
            for ms in 1..=512u64 {
                let now_us = ms * 1_000;
                feed_ready_inputs(&mut node, now_us, &mut seq, &mut cmd_buf, &mut rc_buf);
                let _ = node.step_1khz(now_us);
                let (t, _) = drain_step_frames(&mut node, now_us, &mut dec);
                if t.is_some() {
                    last_t = t;
                }
            }
            assert_eq!(
                last_t.expect("512 ms telemetry").arm_blockers,
                ready_blockers,
                "{rc_policy:?}: stationary dwell ready at 512 ms"
            );

            // (a) Coincident tick 516 ms: joint 0 moves at 0.2 rad/s -> telemetry at EXACT 516 ms
            //     must set VEHICLE_NOT_STATIONARY alongside moving JointTelemetry.
            for ms in 513..=516u64 {
                let now_us = ms * 1_000;
                if ms == 516 {
                    inner.lock().unwrap().vel_rad_s[0] = 0.2;
                }
                feed_ready_inputs(&mut node, now_us, &mut seq, &mut cmd_buf, &mut rc_buf);
                let _ = node.step_1khz(now_us);
                let (t, jt) = drain_step_frames(&mut node, now_us, &mut dec);
                if ms == 516 {
                    let jt = jt.expect("coincident 200 Hz JointTelemetry at 516 ms");
                    assert_eq!(jt.uptime_us, 516_000);
                    let t = t.expect("coincident 250 Hz McuTelemetry at 516 ms");
                    assert_eq!(t.uptime_us, 516_000);
                    assert_eq!(
                        t.arm_blockers,
                        ready_blockers | bbwire::ARM_BLOCKER_VEHICLE_NOT_STATIONARY,
                        "{rc_policy:?}: coincident joint motion must set blocker on 516 ms"
                    );
                }
            }

            // (b) Coincident tick 536 ms: joint 0 returns to 0.0 rad/s (IMU never broke dwell) ->
            //     clears VEHICLE_NOT_STATIONARY on EXACT 536 ms.
            for ms in 517..=536u64 {
                let now_us = ms * 1_000;
                if ms == 536 {
                    inner.lock().unwrap().vel_rad_s[0] = 0.0;
                }
                feed_ready_inputs(&mut node, now_us, &mut seq, &mut cmd_buf, &mut rc_buf);
                let _ = node.step_1khz(now_us);
                let (t, _) = drain_step_frames(&mut node, now_us, &mut dec);
                if ms == 536 {
                    let t = t.expect("coincident 536 ms telemetry");
                    assert_eq!(
                        t.arm_blockers, ready_blockers,
                        "{rc_policy:?}: coincident joint recovery clears blocker at 536 ms"
                    );
                }
            }

            // (c) Coincident tick 556 ms: gyro step 0.2 rad/s -> sets VEHICLE_NOT_STATIONARY on
            //     EXACT 556 ms.
            for ms in 537..=556u64 {
                let now_us = ms * 1_000;
                if ms == 556 {
                    inner.lock().unwrap().next_imu.body_rates_rad_s[0] = 0.2;
                }
                feed_ready_inputs(&mut node, now_us, &mut seq, &mut cmd_buf, &mut rc_buf);
                let _ = node.step_1khz(now_us);
                let (t, _) = drain_step_frames(&mut node, now_us, &mut dec);
                if ms == 556 {
                    let t = t.expect("coincident 556 ms telemetry");
                    assert_eq!(
                        t.arm_blockers,
                        ready_blockers | bbwire::ARM_BLOCKER_VEHICLE_NOT_STATIONARY,
                        "{rc_policy:?}: coincident gyro step must set blocker at 556 ms"
                    );
                }
            }

            // (d) Quiet IMU resumes at 561 ms; 500 ms dwell completes at 1_061 ms -> ready at
            //     1_064 ms, then coincident plant timeout at 1_076 ms sets VEHICLE_NOT_STATIONARY
            //     immediately at 1_076 ms.
            inner.lock().unwrap().next_imu = PlantImuState::level_stationary(0);
            for ms in 557..=1_076u64 {
                let now_us = ms * 1_000;
                if ms == 1_076 {
                    inner.lock().unwrap().fail_step = true;
                }
                feed_ready_inputs(&mut node, now_us, &mut seq, &mut cmd_buf, &mut rc_buf);
                let _ = node.step_1khz(now_us);
                let (t, _) = drain_step_frames(&mut node, now_us, &mut dec);
                if ms == 1_064 {
                    assert_eq!(
                        t.expect("1064 ms telemetry").arm_blockers,
                        ready_blockers,
                        "{rc_policy:?}: gyro recovery dwell clears blocker at 1064 ms"
                    );
                }
                if ms == 1_076 {
                    let t = t.expect("coincident 1076 ms telemetry");
                    assert_eq!(
                        t.arm_blockers,
                        ready_blockers | bbwire::ARM_BLOCKER_VEHICLE_NOT_STATIONARY,
                        "{rc_policy:?}: coincident plant timeout must set blocker at 1076 ms"
                    );
                    assert!(t.imu_fault_count >= 1);
                }
            }

            // (e) Plant recovers at 1_081 ms; after 500 ms dwell (1_581 ms), 1_584 ms is ready.
            inner.lock().unwrap().fail_step = false;
            for ms in 1_077..=1_584u64 {
                let now_us = ms * 1_000;
                feed_ready_inputs(&mut node, now_us, &mut seq, &mut cmd_buf, &mut rc_buf);
                let _ = node.step_1khz(now_us);
                let (t, _) = drain_step_frames(&mut node, now_us, &mut dec);
                if ms == 1_584 {
                    assert_eq!(
                        t.expect("1584 ms telemetry").arm_blockers,
                        ready_blockers,
                        "{rc_policy:?}: plant fault recovery clears blocker at 1584 ms"
                    );
                }
            }
        }

        // 2. Rigid Rover physics coincident-tick motion disturbance across Optional and Required.
        for rc_policy in [RcPolicy::Optional, RcPolicy::Required] {
            let mut node = VirtualReflexNode::with_physics_and_rc_policy(
                VehicleDomain::SurfaceBoat,
                rc_policy,
                SitlConfig::default(),
            );
            let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
            let mut cmd_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut rc_buf = [0u8; CRSF_MAX_PACKET_LEN];
            let mut seq = 1u32;
            let ready_blockers = match rc_policy {
                RcPolicy::Optional => 0,
                RcPolicy::Required => bbwire::ARM_BLOCKER_RC_ARM_SWITCH_LOW,
            };

            for ms in 1..=516u64 {
                let now_us = ms * 1_000;
                match rc_policy {
                    RcPolicy::Optional => {
                        if ms == 510 || (ms > 510 && ms.is_multiple_of(4)) {
                            let mode = if ms == 510 {
                                CompanionMode::Disarmed
                            } else {
                                CompanionMode::HoldPosition
                            };
                            let cmd = CompanionCommand {
                                seq,
                                mcu_session_nonce: node.wire_trunk().session_nonce(),
                                producer_mcu_us: now_us,
                                source_age_us: 0,
                                mode,
                            };
                            seq += 1;
                            let wire =
                                encode_companion_frame(&CompanionFrame::Command(cmd), &mut cmd_buf)
                                    .unwrap();
                            node.feed_companion_bytes(now_us, wire);
                        }
                    }
                    RcPolicy::Required => {
                        if ms.is_multiple_of(4) {
                            node.feed_rc_bytes(
                                now_us,
                                &rc_with_stats(992, 992, 992, 992, false, true, &mut rc_buf),
                            );
                        }
                    }
                }
                if ms == 516 {
                    // Inject a strong cross-current on telemetry tick 516 ms so `sim.step`
                    // produces non-stationary acceleration on this exact tick.
                    node.physics_mut().unwrap().set_current_ned_m_s([4.0, 4.0]);
                }
                let _ = node.step_1khz(now_us);
                let (t, _) = drain_step_frames(&mut node, now_us, &mut dec);
                if ms == 512 {
                    assert_eq!(
                        t.expect("512 ms surface boat telemetry").arm_blockers,
                        ready_blockers
                    );
                }
                if ms == 516 {
                    assert_eq!(
                        t.expect("516 ms surface boat telemetry").arm_blockers,
                        ready_blockers | bbwire::ARM_BLOCKER_VEHICLE_NOT_STATIONARY
                    );
                }
            }
        }

        // 3. Exact 510 / 511 / 512 ms admission-boundary preservation on rigid SurfaceBoat:
        //    post-step telemetry evaluation uses a local copy of StationaryDetector so the
        //    persistent detector's quiet window still starts at 12 ms (pre-step) and arming
        //    succeeds at 512 ms, NOT 511 ms!
        {
            use bbwire::{ArmRequestFrame, PingFrame};

            for (req_ms, expect_ok) in [(510u64, false), (511, false), (512, true)] {
                let mut node = VirtualReflexNode::with_physics_and_rc_policy(
                    VehicleDomain::SurfaceBoat,
                    RcPolicy::Optional,
                    SitlConfig::default(),
                );
                let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
                let mut cbuf = [0u8; MAX_WIRE_FRAME_LEN];
                let mut synced_pong: Option<(u32, u64)> = None;

                for ms in 1..=req_ms {
                    let now_us = ms * 1_000;
                    if ms == 10 {
                        node.physics_mut().unwrap().set_current_ned_m_s([4.0, 4.0]);
                    } else if ms == 11 {
                        node.physics_mut().unwrap().set_current_ned_m_s([0.0, 0.0]);
                    }
                    if ms == 500 {
                        let ping = PingFrame {
                            ping_seq: 1,
                            t1_companion_tx_us: now_us,
                        };
                        node.feed_companion_bytes(
                            now_us,
                            encode_companion_frame(&CompanionFrame::Ping(ping), &mut cbuf).unwrap(),
                        );
                    }
                    if ms == 501 || ms == 502 {
                        let mode = if ms == 501 {
                            CompanionMode::Disarmed
                        } else {
                            CompanionMode::HoldPosition
                        };
                        let cmd = CompanionCommand {
                            seq: u32::try_from(ms - 500).unwrap(),
                            mcu_session_nonce: node.wire_trunk().session_nonce(),
                            producer_mcu_us: now_us,
                            source_age_us: 0,
                            mode,
                        };
                        node.feed_companion_bytes(
                            now_us,
                            encode_companion_frame(&CompanionFrame::Command(cmd), &mut cbuf)
                                .unwrap(),
                        );
                    }
                    if ms == req_ms {
                        let (ping_seq, t3_us) = synced_pong.expect("Pong drained at 500 ms");
                        let arm_req = ArmRequestFrame {
                            seq: 1,
                            mcu_session_nonce: node.wire_trunk().session_nonce(),
                            timestamp_us: now_us,
                            sync_ping_seq: ping_seq,
                            sync_t3_mcu_us: t3_us,
                        };
                        node.feed_companion_bytes(
                            now_us,
                            encode_companion_frame(&CompanionFrame::ArmRequest(arm_req), &mut cbuf)
                                .unwrap(),
                        );
                    }

                    let _ = node.step_1khz(now_us);
                    let mut tx = Vec::new();
                    node.poll_companion_tx(now_us, &mut tx);
                    for &b in &tx {
                        if let Some(Ok(McuFrame::Pong(p))) = dec.push_byte(b) {
                            synced_pong = Some((p.ping_seq, p.t3_mcu_tx_us));
                        }
                    }
                }

                if expect_ok {
                    assert_eq!(
                        node.last_arm_outcome(),
                        Some(Ok(())),
                        "req_ms={req_ms}: expected Ok(())"
                    );
                    assert!(node.mux().is_armed(), "req_ms={req_ms}: expected armed");
                } else {
                    assert_eq!(
                        node.last_arm_outcome(),
                        Some(Err(bbcore::NetworkArmReject::VehicleNotStationary)),
                        "req_ms={req_ms}: expected VehicleNotStationary"
                    );
                    assert!(!node.mux().is_armed(), "req_ms={req_ms}: expected disarmed");
                }
            }
        }
    }

    // spec: sitl-physics / VirtualReflexNode active ParamBlock snapshot and arm_blockers emission
    #[test]
    fn virtual_reflex_node_discards_pre_change_pending_telemetry_and_enforces_domain_switch_stationarity()
     {
        use bbwire::{McuFrame, McuFrameDecoder};

        let drain_frames =
            |node: &mut VirtualReflexNode,
             tx_us: u64,
             dec: &mut McuFrameDecoder<MAX_COBS_BODY_LEN>| {
                let mut tx = Vec::new();
                node.poll_companion_tx(tx_us, &mut tx);
                let mut out = Vec::new();
                for &b in &tx {
                    if let Some(Ok(frame)) = dec.push_byte(b) {
                        out.push(frame);
                    }
                }
                out
            };

        // 1. Both poll orders on Optional -> Required policy switch:
        //    skip_504_poll=false (polled at 504 ms) and skip_504_poll=true (pending 504 ms
        //    telemetry discarded on change at 505 ms). Neither emits pre-change telemetry at 505 ms,
        //    and both emit RC_LINK_LOST (0x04) at 508 ms.
        for skip_504_poll in [false, true] {
            let mut node = VirtualReflexNode::with_physics_and_rc_policy(
                VehicleDomain::Rover,
                RcPolicy::Optional,
                SitlConfig::default(),
            );
            let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
            let mut cbuf = [0u8; MAX_WIRE_FRAME_LEN];
            for ms in 1..=504u64 {
                let now_us = ms * 1_000;
                if ms == 501 || ms == 502 {
                    let mode = if ms == 501 {
                        CompanionMode::Disarmed
                    } else {
                        CompanionMode::HoldPosition
                    };
                    let cmd = CompanionCommand {
                        seq: u32::try_from(ms - 500).unwrap(),
                        mcu_session_nonce: node.wire_trunk().session_nonce(),
                        producer_mcu_us: now_us,
                        source_age_us: 0,
                        mode,
                    };
                    node.feed_companion_bytes(
                        now_us,
                        encode_companion_frame(&CompanionFrame::Command(cmd), &mut cbuf).unwrap(),
                    );
                }
                let _ = node.step_1khz(now_us);
                if !(skip_504_poll && ms == 504) {
                    let frames = drain_frames(&mut node, now_us, &mut dec);
                    if ms == 504 {
                        let t = frames
                            .iter()
                            .find_map(|f| match f {
                                McuFrame::Telemetry(t) => Some(*t),
                                _ => None,
                            })
                            .expect("504 ms Optional ready telemetry");
                        assert_eq!(t.arm_blockers, 0);
                    }
                }
            }

            // Switch to Required before 505 ms and poll at 505 ms.
            node.mux_mut().set_rc_policy(RcPolicy::Required);
            let frames_505 = drain_frames(&mut node, 505_000, &mut dec);
            let snap_505 = frames_505
                .iter()
                .find_map(|f| match f {
                    McuFrame::ParamSnapshot(s) => Some(*s),
                    _ => None,
                })
                .expect("505 ms must emit updated Required ParamSnapshot");
            assert_eq!(
                snap_505.values.unwrap().rc_policy,
                RcPolicy::Required.to_raw()
            );
            assert!(
                !frames_505
                    .iter()
                    .any(|f| matches!(f, McuFrame::Telemetry(_))),
                "skip_504_poll={skip_504_poll}: 505 ms must NOT emit stale pre-change telemetry"
            );

            // Step to 508 ms and verify fresh Required telemetry reports RC_LINK_LOST.
            let mut telem_508 = None;
            for ms in 505..=508u64 {
                let now_us = ms * 1_000;
                let _ = node.step_1khz(now_us);
                for f in drain_frames(&mut node, now_us, &mut dec) {
                    if let McuFrame::Telemetry(t) = f {
                        telem_508 = Some(t);
                    }
                }
            }
            let t = telem_508.expect("508 ms fresh telemetry");
            assert_eq!(t.arm_blockers, bbwire::ARM_BLOCKER_RC_LINK_LOST);
        }

        // 2. Domain-switch telemetry stationarity matrix (including reverse transitions):
        //    - Rover -> Biped (no legged supervisor, mask 0): bit 1 set!
        //    - Rover -> Quadruped (no legged supervisor, mask 0): bit 1 set!
        //    - Quadruped (0x0fff joints) -> Biped (needs 0x1fff + Biped supervisor): bit 1 set!
        //    - Biped (0x1fff joints) -> Quadruped (needs Quadruped supervisor): bit 1 set!
        //    - Reverse: Biped (empty/missing joints, quiet IMU) -> Rover (rigid): bit 1 cleared (0)!
        //    - Reverse: Quadruped (moving joints, quiet IMU) -> Rover (rigid): bit 1 cleared (0)!
        //    - Rigid-to-rigid: Rover (quiet IMU) -> Quadcopter: bit 1 cleared (0)!
        let cases: &[(VehicleDomain, VehicleDomain, bool, bool)] = &[
            (VehicleDomain::Rover, VehicleDomain::Biped, false, true),
            (VehicleDomain::Rover, VehicleDomain::Quadruped, false, true),
            (VehicleDomain::Quadruped, VehicleDomain::Biped, false, true),
            (VehicleDomain::Biped, VehicleDomain::Quadruped, false, true),
            (VehicleDomain::Biped, VehicleDomain::Rover, true, false),
            (VehicleDomain::Quadruped, VehicleDomain::Rover, true, false),
            (
                VehicleDomain::Rover,
                VehicleDomain::Quadcopter,
                false,
                false,
            ),
        ];
        for &(start_d, target_d, corrupt_joints, expect_not_stationary_bit) in cases {
            let mut node = VirtualReflexNode::with_physics_and_rc_policy(
                start_d,
                RcPolicy::Optional,
                SitlConfig::default(),
            );
            if corrupt_joints {
                // Force non-stationary joints on starting legged node to prove reverse transition
                // to rigid uses IMU-only stationarity.
                node.set_joint_telemetry(JointBusTelemetry::empty());
            }
            let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
            let mut cbuf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut seq = 1u32;

            for ms in 1..=504u64 {
                let now_us = ms * 1_000;
                let _ = node.step_1khz(now_us);
                let _ = drain_frames(&mut node, now_us, &mut dec);
            }

            node.mux_mut().set_domain(target_d);
            let mut telem_508 = None;
            for ms in 505..=508u64 {
                let now_us = ms * 1_000;
                if ms == 505 || ms == 506 {
                    let mode = if ms == 505 {
                        CompanionMode::Disarmed
                    } else {
                        CompanionMode::HoldPosition
                    };
                    let cmd = CompanionCommand {
                        seq,
                        mcu_session_nonce: node.wire_trunk().session_nonce(),
                        producer_mcu_us: now_us,
                        source_age_us: 0,
                        mode,
                    };
                    seq += 1;
                    node.feed_companion_bytes(
                        now_us,
                        encode_companion_frame(&CompanionFrame::Command(cmd), &mut cbuf).unwrap(),
                    );
                }
                let _ = node.step_1khz(now_us);
                for f in drain_frames(&mut node, now_us, &mut dec) {
                    if let McuFrame::Telemetry(t) = f {
                        telem_508 = Some(t);
                    }
                }
            }
            let t = telem_508.expect("508 ms post-switch telemetry");
            assert_eq!(t.domain, Some(target_d), "{start_d:?}->{target_d:?}");
            let expected_blockers = if expect_not_stationary_bit {
                bbwire::ARM_BLOCKER_VEHICLE_NOT_STATIONARY
            } else {
                0
            };
            assert_eq!(
                t.arm_blockers, expected_blockers,
                "{start_d:?}->{target_d:?}: unexpected arm_blockers"
            );
        }
    }
}
