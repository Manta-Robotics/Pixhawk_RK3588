/**
 * RK3588 + Pixhawk Rover Control System - Node.js Backend Server
 * Direct web access + Socket.io + UDP bridge for Python MAVLink process.
 */

import express from 'express';
import { GimbalRecording } from './gimbal_recording.js';
import { createPreviewDemand, MediaAlignment, subscribeMediaFrames } from './media_alignment.js';
import { randomUUID } from 'node:crypto';
import { installCinematographyApi } from './cinematography_api.js';
import { ExperimentLive } from './experiment_live.js';
import { ExperimentJournal } from './experiment_journal.js';
import { readExperimentLoggerConfig, installExperimentHistory } from './experiment_history.js';
import { acceptUwb, acceptGimbal, modeMiddleware } from './experiment_sources.js';
import { startExperimentSnapshot } from './experiment_snapshot.js';
import { Server } from 'socket.io';
import { createServer } from 'http';
import path from 'path';
import { fileURLToPath } from 'url';
import fs from 'fs';
import bodyParser from 'body-parser';
import dgram from 'dgram';
import { UwbUsbWorkerSource } from './uwb_usb_worker_source.js';
import { spawn } from 'child_process';
import { createAsyncHealth } from './async_health.js';
import net from 'net';
import os from 'os';
import http from 'http';
import https from 'https';
import { Bonjour } from 'bonjour-service';
import { validateSystemConfig } from '../scripts/validate_config.mjs';
import { isSameOriginRequest, rejectCrossOrigin } from './origin_policy.js';
import { createControlAccess, loadControlPin } from './control_access.js';
import { installUwbVisionApi } from './uwb_vision_service.js';
import { withFollowBearing } from './uwb_follow_source.js';
import { captureSwimmerVisionSample, swimmerVisionInputs, fusionBodyLeftUwb } from './swimmer_vision_input.js';
import { createGimbalWebrtcProxy } from './gimbal_webrtc_proxy.js';
import { WifiLatestDelivery, WIFI_COMPRESSION, restrictCompressionToWifi, emitWifiAwareState } from './wifi_latest_delivery.js';
import { computeBeaconControl, normalizeAngleDeg } from './gimbal_beacon.js';
import { fitBeaconCalibration, generateBeaconCalibrationPoints, assertBeaconCalibrationGrid } from './gimbal_beacon_calibration.js';
import { calibrationUwbObservation, calibrationGimbalPose } from './beacon_calibration_input.js';
import { summarizeBeaconCalibrationReadings } from './beacon_calibration_sampling.js';
import { shapeRoverAxis } from './rover_slew.js';
import { DualThrustRoverLimiter } from './dual_thrust_rover.js';
import { TraditionalManualPropulsion } from './traditional_manual_propulsion.js';
import { UwbFollowController } from './uwb_follow.js';
import { UwbSideFollowController, FOLLOW_MODES } from './uwb_side_follow.js';
import { IntermittentUwbFollow } from './uwb_target_prediction.js';
import { SmoothedUwbPath } from './uwb_path_integration.js';
import { SmoothedUwbOutput } from './uwb_smoothed_output.js';
import { UwbAutoResume } from './uwb_auto_resume.js';
import { holdForMissingUwb, LastUwbPointApproach } from './uwb_loss_policy.js';
import { UwbGpsDriftHold } from './uwb_gps_drift_hold.js';
import { NeuralUwbFollowController } from './neural_uwb_follow.js';
import { NeuralManualPropulsion } from './neural_manual_propulsion.js';
import { UwbTestLogger } from './uwb_test_logger.js';
import {
  acceptGimbalFeedback,
  createGimbalLinkHealth,
  evaluateGimbalLink,
  expectGimbalResponse,
  resetGimbalLinkHealth
} from './gimbal_link_health.js';
import { limitOutgoingGimbalFrame } from './gimbal_frame_limits.js';
import { trackerControlPixels } from './gimbal_geometry.js';
import { SiyiGimbal, decodeSiyiPackets } from './siyi_gimbal.js';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const PROJECT_ROOT = path.resolve(__dirname, '..');
const SYSTEM_CONFIG_FILE = path.resolve(process.env.MANTA_CONFIG_FILE || process.env.MANTA_CONFIG_PATH
  || path.join(PROJECT_ROOT, 'config', 'system.config.json'));
const SIMULATION_MODE = process.env.MANTA_SIMULATION === '1';

function readJsonFile(relativePath, fallback, options = {}) {
  const filePath = path.isAbsolute(relativePath) ? relativePath : path.join(PROJECT_ROOT, relativePath);
  try {
    return JSON.parse(fs.readFileSync(filePath, 'utf8'));
  } catch (error) {
    const message = `[Config] Failed to read ${relativePath}: ${error.message}`;
    if (options.required) throw new Error(message);
    console.error(message);
    return fallback;
  }
}

const config = readJsonFile(SYSTEM_CONFIG_FILE, {}, { required: true });
const configErrors = validateSystemConfig(config);
if (configErrors.length) {
  throw new Error(`[Config] Invalid system.config.json:\n- ${configErrors.join('\n- ')}`);
}
let experimentLoggerConfig;
let experimentConfigError;
try {
  experimentLoggerConfig = readExperimentLoggerConfig(PROJECT_ROOT);
} catch (error) {
  experimentConfigError = '实验日志配置不可读：'+error.message;
  // Keep the existing control server and legacy video playback available during a logger fault.
  experimentLoggerConfig = {directory:path.join(PROJECT_ROOT,'data','experiment_unavailable')};
}
const experimentCalibration = config.experiment?.calibration || {};
const experimentLive = new ExperimentLive({diagnostic:{motor_cmd:config.rover_command_timeout_ms??350,...config.experiment?.diagnostic},
  publish:snapshot=>emitDashboardState('experiment_snapshot',snapshot),journal:(kind,payload)=>experimentJournal.append(kind,payload)});
const experimentJournal = new ExperimentJournal(experimentLive,experimentLoggerConfig,PROJECT_ROOT,{
  calibration:experimentCalibration,channel_mapping:{left:config.rover_left_channel??1,right:config.rover_right_channel??3}});
const motorConfig = readJsonFile('config/motor_config.json', { motors: [] });

const LOGS_DIR = path.resolve(PROJECT_ROOT, config.logs_dir || './logs');
const SYSTEM_LOG_FILE = path.join(LOGS_DIR, 'system.log');
const FLIGHT_CSV_FILE = path.join(LOGS_DIR, 'flight_data.csv');
const UWB_TEST_LOG_DIR = path.join(LOGS_DIR, 'uwb_tests');
const RECORDINGS_DIR = path.resolve(PROJECT_ROOT, (config.recordings && config.recordings.dir) || './recordings/gimbal');
const THERMAL_CLASS_DIR = '/sys/class/thermal';
const NETWORK_CLASS_DIR = '/sys/class/net';

const WEB_HOST = config.web_host || '0.0.0.0';
const WEB_PORT = Number(config.web_port || 3000);
const BRIDGE_HOST = config.bridge_host || '127.0.0.1';
const BRIDGE_COMMAND_PORT = Number(config.bridge_command_port || 14551);
const BRIDGE_TELEMETRY_PORT = Number(config.bridge_telemetry_port || 14552);
const SNAPSHOT_PORT = Number((config.hotspot && config.hotspot.camera_port) || 8090);
const PREFERRED_WIRELESS_INTERFACE = String(config.wireless_interface || 'wlan0');
const PREFERRED_ETHERNET_INTERFACE = String(config.ethernet_interface || 'br-manta');
const CAN_INTERFACE = String(config.can_interface || 'can0');
const MANTA_HOST = String(config.manta_host || 'manta.local');
const MANTA_SERVICE_NAME = String(config.manta_service_name || 'Manta');
const cameraConfig = config.camera || {};
const gimbalConfig = config.gimbal || {};
const GIMBAL_BEACON_CONFIG = gimbalConfig.beacon || {};
const UWB_FOLLOW_CONFIG = config.uwb_follow || {};
const UWB_HOLD_ON_POSITION_LOSS = UWB_FOLLOW_CONFIG.uwb_loss_action === 'last_point_model';
const UWB_USB_ENABLED = config.uwb_usb?.enabled === true;
const usbUwbSource = UWB_USB_ENABLED ? new UwbUsbWorkerSource(config.uwb_usb, config.uwb_dual) : null;
const UWB_ACRO = UWB_FOLLOW_CONFIG.execution_mode === 'acro';
const UWB_RELATIVE_IMU = UWB_FOLLOW_CONFIG.execution_mode === 'relative_imu';
const UWB_RELATIVE_NMPC = UWB_RELATIVE_IMU && UWB_FOLLOW_CONFIG.relative_nmpc?.enabled === true;
const UWB_FOLLOW_ENABLED = UWB_FOLLOW_CONFIG.enabled === true;
const UWB_FOLLOW_RATE_HZ = Math.max(2, Math.min(20, Number(UWB_FOLLOW_CONFIG.control_rate_hz || 10)));
const uwbControllerConfig = {
  ...UWB_FOLLOW_CONFIG,
  bearing_sign: GIMBAL_BEACON_CONFIG.yaw_source_sign ?? UWB_FOLLOW_CONFIG.bearing_sign,
  bearing_scale: GIMBAL_BEACON_CONFIG.yaw_source_scale ?? UWB_FOLLOW_CONFIG.bearing_scale,
  bearing_offset_deg: GIMBAL_BEACON_CONFIG.yaw_offset_deg ?? UWB_FOLLOW_CONFIG.bearing_offset_deg,
  neural_model_path: path.resolve(PROJECT_ROOT, UWB_FOLLOW_CONFIG.neural_model_path || 'models/smart_usv_uwb_policy.json')
};
const smoothedUwbOutput = new SmoothedUwbOutput();
// Coordinate admission and controller selection are independent settings.
const directUwbGuidance = UWB_FOLLOW_CONFIG.direct_control ?? (UWB_FOLLOW_CONFIG.control_input === 'raw');
const intermittentUwbFollow = new IntermittentUwbFollow(UWB_FOLLOW_CONFIG.prediction, uwbControllerConfig);
const uwbAutoResume = new UwbAutoResume(uwbControllerConfig);
const lastUwbPointApproach = new LastUwbPointApproach(uwbControllerConfig);
const uwbGpsDriftHold = new UwbGpsDriftHold(uwbControllerConfig);
let startUwbFollowRequest = null;
const traditionalUwbFollowController = new UwbFollowController({ ...uwbControllerConfig, manual_propulsion: 'single_side' });
const sideUwbFollowController = new UwbSideFollowController({ ...uwbControllerConfig,
  relative_nmpc: { ...uwbControllerConfig.relative_nmpc, enabled: false },
  side_receiver_fov_half_deg: config.uwb_dual?.receiver_fov_half_deg });
let uwbFollowMode = 'rear';
const uwbPathPlanner = new SmoothedUwbPath(traditionalUwbFollowController.config);
let neuralUwbFollowController = null;
let neuralUwbFollowLoadError = null;
try {
  neuralUwbFollowController = new NeuralUwbFollowController(uwbControllerConfig);
} catch (error) {
  neuralUwbFollowLoadError = error.message;
  console.error(`[UWB Follow] Neural policy unavailable: ${error.message}`);
}
let uwbTrackingMethod = String(UWB_FOLLOW_CONFIG.tracking_method || 'traditional').trim().toLowerCase() === 'neural'
  && neuralUwbFollowController ? 'neural' : 'traditional';
let uwbFollowController = uwbTrackingMethod === 'neural'
  ? neuralUwbFollowController : traditionalUwbFollowController;
const uwbTestLogger = new UwbTestLogger(UWB_TEST_LOG_DIR, { flushRows: UWB_FOLLOW_RATE_HZ });
let uwbFollowState = {
  active: false,
  status: 'idle',
  reason: 'not_started',
  trackingMethod: uwbTrackingMethod,
  followMode: uwbFollowMode,
  sideDistanceM: sideUwbFollowController.options.distance_m,
  controlMode: 'auto',
  requiredFlightMode: null,
  navigationAvailable: false,
  commandFrame: 'BODY_RELATIVE',
  relativeBodyM: { x: 0, y: 0 },
  forwardSpeedMps: 0,
  yawRateDegS: 0,
  yawRateRadS: 0,
  throttlePercent: 0,
  steeringDegrees: 0,
  velocityNed: { x: 0, y: 0 },
  updatedAt: Date.now()
};
let uwbFollowTransitionBusy = false;
let uwbFollowTransitionId = 0;
let uwbFollowControlMode = 'auto';
let uwbHoldingEnteredAt = 0;
let uwbHoldingManualConfirmedAt = 0;
let uwbHoldingModeRequestedAt = 0;
let uwbResumeStartedAt = 0;
let uwbResumeModeRequestedAt = 0;

const PWM_MIN = Number(config.min_motor_pwm || 1000);
const PWM_MAX = Number(config.max_motor_pwm || 2000);
const PWM_CENTER = Number(config.default_motor_pwm || 1500);

const ROVER_THROTTLE_MIN = Number(config.rover_throttle_min ?? -100);
const ROVER_THROTTLE_MAX = Number(config.rover_throttle_max ?? 100);
const ROVER_MANUAL_THROTTLE_LIMIT = Math.max(
  0,
  Math.min(100, Number(config.rover_manual_throttle_limit_percent ?? 100))
);
const ROVER_STEERING_MIN = Number(config.rover_steering_min ?? -45);
const ROVER_STEERING_MAX = Number(config.rover_steering_max ?? 45);
const ROVER_MANUAL_STEERING_LIMIT_PERCENT = Math.max(
  0,
  Math.min(100, Number(config.rover_manual_steering_limit_percent ?? 100))
);
const ROVER_MANUAL_STEERING_LIMIT = Math.max(
  Math.abs(ROVER_STEERING_MIN),
  Math.abs(ROVER_STEERING_MAX)
) * ROVER_MANUAL_STEERING_LIMIT_PERCENT / 100;
const ROVER_LEFT_CHANNEL = Number(config.rover_left_channel ?? 1);
const ROVER_RIGHT_CHANNEL = Number(config.rover_right_channel ?? 3);
const ROVER_CONTROL_PROTOCOL = String(config.rover_control_protocol || 'manual_control').trim().toLowerCase();
const ROVER_COMMAND_TIMEOUT_MS = Math.max(200, Number(config.rover_command_timeout_ms || 350));
const UWB_HOLD_MODE_RETRY_MS = 500;
const UWB_HOLD_NEUTRAL_TIMEOUT_MS = 1500;
const UWB_RESUME_MODE_TIMEOUT_MS = 5000;
const UWB_HOLD_PWM_TOLERANCE = 20;
const ROVER_MANUAL_THROTTLE_DEADBAND = Math.max(0, Number(config.rover_manual_throttle_deadband_percent ?? 4));
const ROVER_MANUAL_STEERING_DEADBAND = Math.max(0, Number(config.rover_manual_steering_deadband_deg ?? 2));
const ROVER_MANUAL_INPUT_EXPO = Math.max(1, Number(config.rover_manual_input_expo ?? 1.4));
const ROVER_MANUAL_SLEW_RATE_HZ = Math.max(10, Math.min(50, Number(config.rover_manual_slew_rate_hz || 20)));
const manualPropulsionConfig = {
  throttle_limit: ROVER_MANUAL_THROTTLE_LIMIT,
  steering_limit: ROVER_MANUAL_STEERING_LIMIT,
  throttle_span: Math.max(Math.abs(ROVER_THROTTLE_MIN), Math.abs(ROVER_THROTTLE_MAX)),
  steering_span: Math.max(Math.abs(ROVER_STEERING_MIN), Math.abs(ROVER_STEERING_MAX)),
  throttle_accel_percent_s: config.rover_manual_throttle_accel_percent_s,
  throttle_decel_percent_s: config.rover_manual_throttle_decel_percent_s,
  steering_slew_deg_s: config.rover_manual_steering_slew_deg_s,
  reverse_neutral_ms: config.rover_manual_reverse_neutral_ms,
  maximum_dt_s: 2 / ROVER_MANUAL_SLEW_RATE_HZ,
  throttle_deadband: ROVER_MANUAL_THROTTLE_DEADBAND,
  steering_deadband: ROVER_MANUAL_STEERING_DEADBAND,
  input_expo: ROVER_MANUAL_INPUT_EXPO
};
const manualRoverSlew = new DualThrustRoverLimiter(manualPropulsionConfig);
const neuralManualPropulsion = new NeuralManualPropulsion(manualPropulsionConfig);
const traditionalManualPropulsion = new TraditionalManualPropulsion({
  throttle_limit: Math.min(ROVER_MANUAL_THROTTLE_LIMIT, traditionalUwbFollowController.config.relativeThrottleLimitPercent),
  steering_limit: Math.min(ROVER_MANUAL_STEERING_LIMIT, traditionalUwbFollowController.config.relativeSteeringLimitDeg),
  throttle_span: Math.max(Math.abs(ROVER_THROTTLE_MIN), Math.abs(ROVER_THROTTLE_MAX)),
  steering_span: Math.max(Math.abs(ROVER_STEERING_MIN), Math.abs(ROVER_STEERING_MAX)),
  steering_slew_deg_s: traditionalUwbFollowController.config.steeringSlewDegS,
  throttle_accel_percent_s: traditionalUwbFollowController.config.throttleAccelPercentS,
  throttle_decel_percent_s: traditionalUwbFollowController.config.throttleDecelPercentS,
  reverse_neutral_ms: config.rover_manual_reverse_neutral_ms,
  side_switch_neutral_ms: config.rover_manual_side_switch_neutral_ms,
  maximum_dt_s: 2 / UWB_FOLLOW_RATE_HZ
});
const HARDWARE_FEEDBACK_TIMEOUT_MS = Math.max(1000, Number(config.hardware_feedback_timeout_ms || 3000));
const IMU_CALIBRATION_POSITIONS = {
  1: 'LEVEL',
  2: 'LEFT',
  3: 'RIGHT',
  4: 'NOSEDOWN',
  5: 'NOSEUP',
  6: 'BACK'
};

if (!fs.existsSync(LOGS_DIR)) {
  fs.mkdirSync(LOGS_DIR, { recursive: true });
}

if (!fs.existsSync(RECORDINGS_DIR)) {
  fs.mkdirSync(RECORDINGS_DIR, { recursive: true });
}

if (!fs.existsSync(FLIGHT_CSV_FILE)) {
  fs.writeFileSync(
    FLIGHT_CSV_FILE,
    'timestamp,lat,lon,alt,roll,pitch,yaw,vx,vy,vz,voltage,current,percentage,flight_mode,armed\n'
  );
}

const enabledChannels = new Set(
  (motorConfig.motors || [])
    .filter((motor) => motor.enabled !== false)
    .map((motor) => Number(motor.channel))
    .filter((channel) => Number.isInteger(channel) && channel >= 1 && channel <= 8)
);

if (enabledChannels.size === 0) {
  for (let channel = 1; channel <= 8; channel += 1) {
    enabledChannels.add(channel);
  }
}

if (!enabledChannels.has(ROVER_LEFT_CHANNEL) || !enabledChannels.has(ROVER_RIGHT_CHANNEL)) {
  const leftEnabled = enabledChannels.has(ROVER_LEFT_CHANNEL);
  const rightEnabled = enabledChannels.has(ROVER_RIGHT_CHANNEL);
  console.warn(
    `[Config] Rover channels not enabled in motor_config: left=${ROVER_LEFT_CHANNEL} (${leftEnabled}), right=${ROVER_RIGHT_CHANNEL} (${rightEnabled})`
  );
}

const app = express();
if (SIMULATION_MODE) {
  if (WEB_HOST !== '127.0.0.1' || BRIDGE_HOST !== '127.0.0.1'
      || BRIDGE_COMMAND_PORT !== 15551 || BRIDGE_TELEMETRY_PORT !== 15552
      || config.serial_port !== '/dev/manta-sitl-virtual') {
    throw new Error('Simulation requires the isolated local transport configuration');
  }
  app.use((req, res, next) => {
    res.setHeader('X-Manta-Mode', 'Local-PC-SITL');
    if (/^\/api\/(gimbal|camera|vision|calibration|system|network|bluetooth|wifi|hotspot)(\/|$)/.test(req.path)) {
      return res.status(501).json({success:false, message:'Hardware API disabled in local simulation.'});
    }
    next();
  });
}
app.disable('x-powered-by');
const httpServer = createServer(app);
const io = new Server(httpServer, {
  allowRequest: (request, callback) => callback(null, isSameOriginRequest(request)),
  transports: ['polling', 'websocket'],
  perMessageDeflate: WIFI_COMPRESSION
});

const wirelessAddresses = () => os.networkInterfaces()[String(config.wireless_interface || 'wlan0')] || [];
restrictCompressionToWifi(io, wirelessAddresses);
const wifiDelivery = new WifiLatestDelivery({ wirelessAddresses, maxInFlight: 2 });
function emitDashboardState(event, value, options) {
  if(event==='uwb_follow_update'||event==='gimbal_state')refreshExperimentModes();
  if(event==='rover_control_update'&&[value.leftPwm,value.rightPwm].every(Number.isFinite)){
    const origin=String(value.source??'').toUpperCase();
    if(origin)experimentLive.modes({control_owner:origin.startsWith('UWB')?'uwb':/WEB|SOCKET|MANUAL/.test(origin)?'manual':'other'});
  }
  emitWifiAwareState(io, wifiDelivery, event, value, options);
}

const controlAccess = createControlAccess({
  pin: loadControlPin(PROJECT_ROOT),
  onControlLost(reason) {
    if (reason === 'transport_lost') {
      if (uwbFollowState.active || uwbFollowTransitionBusy || uwbAutoResume.pending) return true;
      const current = systemState.roverControl || {}, target = manualRoverSlew.target || {};
      if (Number(current.throttle) || Number(current.steering) || Number(target.throttle) || Number(target.steering)) {
        forceNeutralRoverControl('CONTROL_OWNER_DISCONNECTED', 'control_owner_disconnected');
      }
      return false;
    }
    stopUwbFollow(reason, { disarm: true });
    uwbVisionService.stop();
    forceNeutralRoverControl('CONTROL_SESSION_ENDED', reason);
    if (isVisionActive()) stopVision();
    return false;
  },
  onChange() {
    for (const socket of io.sockets.sockets.values()) {
      socket.emit('control_session', controlAccess.state(socket.data.controlSession, socket.data.controlClient));
    }
  }
});
io.use(controlAccess.authenticateSocket);

const commandSocket = dgram.createSocket('udp4');
const telemetrySocket = dgram.createSocket('udp4');
const FFMPEG_BIN = process.env.FFMPEG_BIN || 'ffmpeg';

const GIMBAL_PROTOCOL = String(gimbalConfig.protocol || 'ztd095').toLowerCase();
const IS_SIYI = GIMBAL_PROTOCOL === 'siyi';
const siyiGimbal = IS_SIYI ? new SiyiGimbal({ ...gimbalConfig.siyi,
  pitch_min_deg: gimbalConfig.axis?.pitch_min_deg,
  pitch_max_deg: gimbalConfig.axis?.pitch_max_deg
}) : null;
let siyiPollTimer = null;
const GIMBAL_FRAME_LENGTH = 44;
const GIMBAL_COMMAND_HZ = Math.max(1, Number(gimbalConfig.command_hz || 25));
const GIMBAL_COMMAND_INTERVAL_MS = Math.round(1000 / GIMBAL_COMMAND_HZ);
const GIMBAL_CONTROL_TRANSPORT = String(gimbalConfig.control_transport || 'uart').trim().toLowerCase();
const GIMBAL_SERIAL_PORT = String(gimbalConfig.serial_port || '/dev/ttyS3');
const GIMBAL_BAUD_RATE = Number(gimbalConfig.baud_rate || 115200);
const GIMBAL_UDP_HOST = String(gimbalConfig.udp_host || '').trim();
const GIMBAL_UDP_PORT = Number(gimbalConfig.udp_port || 9554);
const GIMBAL_AXIS = gimbalConfig.axis || {};
const GIMBAL_MAX_PIXEL_X = Math.max(1, Number(GIMBAL_AXIS.max_pixel_x || 960));
const GIMBAL_MAX_PIXEL_Y = Math.max(1, Number(GIMBAL_AXIS.max_pixel_y || 540));
const GIMBAL_MAX_RATE_DPS = Math.max(1, Number(GIMBAL_AXIS.max_rate_dps || 100));
const GIMBAL_YAW_SIGN = Number(GIMBAL_AXIS.yaw_sign || 1) < 0 ? -1 : 1;
const GIMBAL_PITCH_SIGN = Number(GIMBAL_AXIS.pitch_sign || 1) < 0 ? -1 : 1;
const GIMBAL_CLICK_RATE_GAIN = Number(GIMBAL_AXIS.click_rate_gain || 0.025);
const GIMBAL_CLICK_RATE_DPS = Math.max(1, Number(GIMBAL_AXIS.click_rate_dps || 65));
const GIMBAL_CLICK_YAW_FOV_DEG = Math.max(1, Number(GIMBAL_AXIS.click_yaw_fov_deg || 90));
const GIMBAL_CLICK_PITCH_FOV_DEG = Math.max(1, Number(GIMBAL_AXIS.click_pitch_fov_deg || 54));
const GIMBAL_CLICK_DURATION_SCALE = Math.max(0.1, Number(GIMBAL_AXIS.click_duration_scale || 1.0));
const GIMBAL_CLICK_EXTRA_MS = Math.max(0, Number(GIMBAL_AXIS.click_extra_ms || 0));
const GIMBAL_TRACK_RATE_GAIN = Number(GIMBAL_AXIS.track_rate_gain || 0.06);
const GIMBAL_TRACK_ANGLE_GAIN = Number(GIMBAL_AXIS.track_angle_gain || 2.0);
const GIMBAL_DEADZONE_PX = Math.max(0, Number(GIMBAL_AXIS.deadzone_px || 12));
const GIMBAL_TRACK_HOLD_ZONE_PX = Math.max(GIMBAL_DEADZONE_PX, Number(GIMBAL_AXIS.track_hold_zone_px || 42));
const GIMBAL_TRACK_FAST_ZONE_PX = Math.max(GIMBAL_TRACK_HOLD_ZONE_PX + 1, Number(GIMBAL_AXIS.track_fast_zone_px || 260));
const GIMBAL_RATE_SLEW_DPS = Math.max(1, Number(GIMBAL_AXIS.rate_slew_dps || 8));
const GIMBAL_TRACK_HOLD_MS = Math.max(120, Number(GIMBAL_AXIS.track_hold_ms || 340));
const GIMBAL_TRACK_PULSE_MS = Math.max(60, Number(GIMBAL_AXIS.track_pulse_ms || 120));
const GIMBAL_TRACK_COOLDOWN_MS = Math.max(80, Number(GIMBAL_AXIS.track_cooldown_ms || 380));
const GIMBAL_TRACK_CONFIRM_FRAMES = Math.max(1, Number(GIMBAL_AXIS.track_confirm_frames || 2));
const GIMBAL_TRACK_MIN_RATE_DPS = Math.max(1, Number(GIMBAL_AXIS.track_min_rate_dps || 7));
const GIMBAL_TRACK_MAX_PULSE_RATE_DPS = Math.max(GIMBAL_TRACK_MIN_RATE_DPS, Number(GIMBAL_AXIS.track_max_pulse_rate_dps || 24));
const GIMBAL_TRACK_CONTROL_MODE = String(GIMBAL_AXIS.track_control_mode || 'smooth_rate').trim().toLowerCase();
const GIMBAL_TRACK_TARGET_TIMEOUT_MS = Math.max(200, Number(GIMBAL_AXIS.track_target_timeout_ms || 650));
const GIMBAL_TRACK_RATE_STEP_DPS = Math.max(0.2, Number(GIMBAL_AXIS.track_rate_step_dps || 1.2));
const GIMBAL_TRACK_MINOR_AXIS_SCALE = Math.max(0, Math.min(1, Number(GIMBAL_AXIS.track_minor_axis_scale ?? 0.45)));
const GIMBAL_TRACK_HOLD_ENTER_PX = Math.max(2, Number(GIMBAL_AXIS.track_hold_enter_px || 24));
const GIMBAL_TRACK_HOLD_EXIT_PX = Math.max(GIMBAL_TRACK_HOLD_ENTER_PX + 1, Number(GIMBAL_AXIS.track_hold_exit_px || 44));
const GIMBAL_TRACK_HOLD_ENTER_X_PX = Math.max(2, Number(GIMBAL_AXIS.track_hold_enter_x_px || GIMBAL_TRACK_HOLD_ENTER_PX));
const GIMBAL_TRACK_HOLD_ENTER_Y_PX = Math.max(2, Number(GIMBAL_AXIS.track_hold_enter_y_px || GIMBAL_TRACK_HOLD_ENTER_PX));
const GIMBAL_TRACK_HOLD_EXIT_X_PX = Math.max(GIMBAL_TRACK_HOLD_ENTER_X_PX + 1, Number(GIMBAL_AXIS.track_hold_exit_x_px || GIMBAL_TRACK_HOLD_EXIT_PX));
const GIMBAL_TRACK_HOLD_EXIT_Y_PX = Math.max(GIMBAL_TRACK_HOLD_ENTER_Y_PX + 1, Number(GIMBAL_AXIS.track_hold_exit_y_px || GIMBAL_TRACK_HOLD_EXIT_PX));
const GIMBAL_FACE_TRACK = gimbalConfig.face || {};
const GIMBAL_FACE_KEEP_WARM = !SIMULATION_MODE && GIMBAL_FACE_TRACK.keep_warm !== false;
const GIMBAL_FACE_PREWARM = GIMBAL_FACE_TRACK.prewarm !== false;
const GIMBAL_FACE_PROFILE_NAME = String(GIMBAL_FACE_TRACK.active_profile || 'balanced').trim().toLowerCase();
const GIMBAL_FACE_PROFILE_DEFAULTS = { quality: 512, balanced: 384, fast: 320 };
const GIMBAL_FACE_PROFILE_CONFIG = (GIMBAL_FACE_TRACK.profiles && GIMBAL_FACE_TRACK.profiles[GIMBAL_FACE_PROFILE_NAME]) || {};
const GIMBAL_FACE_IMGSZ = Math.max(160, Number(
  GIMBAL_FACE_PROFILE_CONFIG.imgsz
  ?? GIMBAL_FACE_TRACK.imgsz
  ?? GIMBAL_FACE_PROFILE_DEFAULTS[GIMBAL_FACE_PROFILE_NAME]
  ?? GIMBAL_FACE_PROFILE_DEFAULTS.balanced
));
const GIMBAL_FACE_TRACK_HOLD_ENTER_X_PX = Math.max(2, Number(GIMBAL_FACE_TRACK.track_hold_enter_x_px || GIMBAL_TRACK_HOLD_ENTER_X_PX));
const GIMBAL_FACE_TRACK_HOLD_ENTER_Y_PX = Math.max(2, Number(GIMBAL_FACE_TRACK.track_hold_enter_y_px || GIMBAL_TRACK_HOLD_ENTER_Y_PX));
const GIMBAL_FACE_TRACK_HOLD_EXIT_X_PX = Math.max(GIMBAL_FACE_TRACK_HOLD_ENTER_X_PX + 1, Number(GIMBAL_FACE_TRACK.track_hold_exit_x_px || GIMBAL_TRACK_HOLD_EXIT_X_PX));
const GIMBAL_FACE_TRACK_HOLD_EXIT_Y_PX = Math.max(GIMBAL_FACE_TRACK_HOLD_ENTER_Y_PX + 1, Number(GIMBAL_FACE_TRACK.track_hold_exit_y_px || GIMBAL_TRACK_HOLD_EXIT_Y_PX));
const GIMBAL_TRACK_HOLD_SPEED_PX_S = Math.max(1, Number(GIMBAL_AXIS.track_hold_speed_px_s || 55));
const GIMBAL_TRACK_HOLD_ENTER_SPEED_PX_S = Math.max(1, Number(GIMBAL_AXIS.track_hold_enter_speed_px_s || GIMBAL_TRACK_HOLD_SPEED_PX_S));
const GIMBAL_TRACK_HOLD_EXIT_SPEED_PX_S = Math.max(GIMBAL_TRACK_HOLD_ENTER_SPEED_PX_S + 1, Number(GIMBAL_AXIS.track_hold_exit_speed_px_s || GIMBAL_TRACK_HOLD_SPEED_PX_S * 1.25));
const GIMBAL_TRACK_NEAR_GAIN = Math.max(0.1, Number(GIMBAL_AXIS.track_near_angle_gain || 0.9));
const GIMBAL_TRACK_FAR_GAIN = Math.max(GIMBAL_TRACK_NEAR_GAIN, Number(GIMBAL_AXIS.track_far_angle_gain || GIMBAL_TRACK_ANGLE_GAIN));
const GIMBAL_TRACK_FEEDFORWARD_GAIN = Math.max(0, Number(GIMBAL_AXIS.track_feedforward_gain ?? 0.28));
const GIMBAL_TRACK_VELOCITY_ALPHA = clamp(Number(GIMBAL_AXIS.track_velocity_alpha ?? 0.62), 0.05, 1);
const GIMBAL_TRACK_VELOCITY_DEADBAND_PX_S = Math.max(0, Number(GIMBAL_AXIS.track_velocity_deadband_px_s ?? 18));
const GIMBAL_TRACK_VELOCITY_DECAY = clamp(Number(GIMBAL_AXIS.track_velocity_decay ?? 0.86), 0.1, 1);
const GIMBAL_TRACK_GYRO_DAMPING = Math.max(0, Number(GIMBAL_AXIS.track_gyro_damping ?? 0.55));
const GIMBAL_TRACK_PREDICTION_MS = Math.max(0, Number(GIMBAL_AXIS.track_prediction_ms || 180));
const GIMBAL_TRACK_LATENCY_LEAD_MS = Math.max(0, Number(GIMBAL_AXIS.track_latency_lead_ms || 0));
const GIMBAL_TRACK_DETECTOR_AGE_LEAD = clamp(Number(GIMBAL_AXIS.track_detector_age_lead ?? 0), 0, 1.5);
const GIMBAL_TRACK_SPEED_LEAD_MS = Math.max(0, Number(GIMBAL_AXIS.track_speed_lead_ms || 0));
const GIMBAL_TRACK_FAST_SPEED_PX_S = Math.max(1, Number(GIMBAL_AXIS.track_fast_speed_px_s || 900));
const GIMBAL_TRACK_RECOVERY_MS = Math.max(500, Number(GIMBAL_AXIS.track_recovery_ms || 2000));
const GIMBAL_TRACK_PREDICTION_MAX_RATE_DPS = Math.max(1, Number(GIMBAL_AXIS.track_prediction_max_rate_dps || 14));
const GIMBAL_TRACK_MAX_ACCEL_DPS2 = Math.max(1, Number(GIMBAL_AXIS.track_max_accel_dps2 || 120));
const GIMBAL_TRACK_MAX_JERK_DPS3 = Math.max(1, Number(GIMBAL_AXIS.track_max_jerk_dps3 || 720));
const GIMBAL_TRACK_BRAKE_ACCEL_DPS2 = Math.max(GIMBAL_TRACK_MAX_ACCEL_DPS2, Number(GIMBAL_AXIS.track_brake_accel_dps2 || 220));
const GIMBAL_TRACK_BRAKE_JERK_DPS3 = Math.max(GIMBAL_TRACK_MAX_JERK_DPS3, Number(GIMBAL_AXIS.track_brake_jerk_dps3 || 1400));
const GIMBAL_TRACK_RESPONSE_SECONDS = Math.max(0.04, Number(GIMBAL_AXIS.track_response_seconds || 0.16));
const GIMBAL_TRACK_COUNTER_BRAKE_MS = clamp(Math.round(Number(GIMBAL_AXIS.track_counter_brake_ms ?? 120)), 0, 360);
const GIMBAL_TRACK_OUTPUT_DEADBAND_DPS = Math.max(0, Number(GIMBAL_AXIS.track_output_deadband_dps ?? 0));
const GIMBAL_TRACK_COUNTER_BRAKE_GAIN = Math.max(0, Number(GIMBAL_AXIS.track_counter_brake_gain ?? 0.18));
const GIMBAL_TRACK_COUNTER_BRAKE_MIN_DPS = Math.max(0.5, Number(GIMBAL_AXIS.track_counter_brake_min_dps || 7));
const GIMBAL_TRACK_COUNTER_BRAKE_MAX_DPS = Math.max(GIMBAL_TRACK_COUNTER_BRAKE_MIN_DPS, Number(GIMBAL_AXIS.track_counter_brake_max_dps || 18));
const GIMBAL_YAW_MIN_DEG = Number(GIMBAL_AXIS.yaw_min_deg ?? -150);
const GIMBAL_YAW_MAX_DEG = Number(GIMBAL_AXIS.yaw_max_deg ?? 150);
const GIMBAL_PITCH_MIN_DEG = Number(GIMBAL_AXIS.pitch_min_deg ?? -150);
const GIMBAL_PITCH_MAX_DEG = Number(GIMBAL_AXIS.pitch_max_deg ?? 150);
const GIMBAL_PITCH_RATE_MIN_FEEDBACK_DEG = Number(GIMBAL_AXIS.pitch_home_feedback_deg ?? GIMBAL_PITCH_MIN_DEG);
const GIMBAL_SOFT_LIMIT_BRAKE_DEG = Math.max(0.5, Number(GIMBAL_AXIS.soft_limit_brake_deg || 8));
const GIMBAL_CLICK_TARGET_HOLD_MS = Math.max(40, Number(GIMBAL_AXIS.click_target_hold_ms || 120));
const GIMBAL_CLICK_CONTROL_MODE = String(GIMBAL_AXIS.click_control_mode || 'rate').trim().toLowerCase();
const GIMBAL_CLICK_HOLD_MIN_MS = Math.max(60, Number(GIMBAL_AXIS.click_hold_min_ms || 120));
const GIMBAL_CLICK_HOLD_MAX_MS = Math.max(GIMBAL_CLICK_HOLD_MIN_MS, Number(GIMBAL_AXIS.click_hold_max_ms || 520));
const GIMBAL_BEACON_DRY_RUN = GIMBAL_BEACON_CONFIG.dry_run !== false;
const gimbalCalibration = gimbalConfig.calibration || {};
const GIMBAL_CALIB_WIDTH = Math.max(1, Number(gimbalCalibration.width || 1920));
const GIMBAL_CALIB_HEIGHT = Math.max(1, Number(gimbalCalibration.height || 1080));
const GIMBAL_CALIB_FX = Number(gimbalCalibration.fx || ((GIMBAL_CALIB_WIDTH * 0.5) / Math.tan((GIMBAL_CLICK_YAW_FOV_DEG * Math.PI / 180) * 0.5)));
const GIMBAL_CALIB_FY = Number(gimbalCalibration.fy || ((GIMBAL_CALIB_HEIGHT * 0.5) / Math.tan((GIMBAL_CLICK_PITCH_FOV_DEG * Math.PI / 180) * 0.5)));
const GIMBAL_CALIB_CX = Number(gimbalCalibration.cx ?? (GIMBAL_CALIB_WIDTH * 0.5));
const GIMBAL_CALIB_CY = Number(gimbalCalibration.cy ?? (GIMBAL_CALIB_HEIGHT * 0.5));
const GIMBAL_CALIB_DIST = Array.isArray(gimbalCalibration.distortion)
  ? gimbalCalibration.distortion.map((value) => Number(value) || 0)
  : [0, 0, 0, 0, 0];
const gimbalVideoConfig = gimbalConfig.video || {};
const GIMBAL_STREAM_PROXY_PORT = Number(gimbalVideoConfig.proxy_port || 8091);
const GIMBAL_LOCAL_STREAM_URL = String(gimbalVideoConfig.local_stream_url || `http://127.0.0.1:${GIMBAL_STREAM_PROXY_PORT}/stream.mjpg`);
const GIMBAL_VIDEO_TRANSPORT = String(gimbalVideoConfig.transport || '').trim().toLowerCase();
const GIMBAL_RTSP_INPUT = String(gimbalVideoConfig.recognition_input || gimbalVideoConfig.rtsp_input || gimbalVideoConfig.input_url || '').trim();
const GIMBAL_VIDEO_INPUT = GIMBAL_RTSP_INPUT || String(gimbalVideoConfig.input_url || '').trim();
const GIMBAL_RECORD_INPUT = String(gimbalVideoConfig.record_input || gimbalVideoConfig.recording_input || GIMBAL_VIDEO_INPUT).trim();
const GIMBAL_RECORD_STREAM_INDEX = clamp(Math.round(Number(gimbalVideoConfig.record_stream_index || 1)), 0, 3);
const GIMBAL_RECORD_STREAM_QUALITY = clamp(Math.round(Number(gimbalVideoConfig.record_stream_quality || 0)), 0, 5);
const GIMBAL_RECORD_CODEC = String(gimbalVideoConfig.record_codec || 'h264_rkmpp').trim() || 'h264_rkmpp';
const GIMBAL_RECORD_BITRATE = String(gimbalVideoConfig.record_bitrate || '12M').trim();
const gimbalFocusConfig = gimbalConfig.focus || {};
let gimbalStream = null;
let gimbalReadStream = null;
let gimbalUdpSocket = null;
let gimbalCommandTimer = null;
let gimbalHoldUntil = 0;
let gimbalLastFrame = Buffer.alloc(GIMBAL_FRAME_LENGTH, 0);
let gimbalTxEnabled = false;
let gimbalTrackProcess = null;
let followFusionOwnsTracker = false;
let experimentTrackGeneration = 0;
let experimentTrackWorker = null;
let gimbalTrackRestartTimer = null;
let gimbalTrackStopRequested = false;
let gimbalLastRateX = 0;
let gimbalLastRateY = 0;
let gimbalStopFramesRemaining = 0;
let gimbalPendingHomeSource = '';
let gimbalTrackNextMoveAt = 0;
let gimbalTrackLastDirection = '';
let gimbalTrackDirectionCount = 0;
let gimbalTrackDesiredRateX = 0;
let gimbalTrackDesiredRateY = 0;
let gimbalTrackRateAccelX = 0;
let gimbalTrackRateAccelY = 0;
let gimbalTrackFilteredVx = 0;
let gimbalTrackFilteredVy = 0;
let gimbalTrackLastMovingDesiredX = 0;
let gimbalTrackLastMovingDesiredY = 0;
let gimbalTrackCounterBrakeUntil = 0;
let gimbalTrackCounterBrakeX = 0;
let gimbalTrackCounterBrakeY = 0;
let gimbalTrackCounterBrakeSettled = true;
let gimbalTrackCommandPauseUntil = 0;
let gimbalTrackTarget = null;
let swimmerVisionSample = null;
let gimbalTrackHolding = true;
let gimbalTrackLastTargetAt = 0;
let gimbalRxBuffer = Buffer.alloc(0);
let gimbalFeedbackParseBuffer = Buffer.alloc(0);
let gimbalLastRx = { ascii: '', hex: '', updatedAt: null };
const gimbalLinkHealth = createGimbalLinkHealth(HARDWARE_FEEDBACK_TIMEOUT_MS);
const gimbalState = {
  enabled: Boolean(gimbalConfig.enabled),
  connected: false,
  portOpen: false,
  linkStatus: 'offline',
  protocol: GIMBAL_PROTOCOL,
  model: String(gimbalConfig.model || 'ZTD095'),
  capabilities: { osd: !IS_SIYI, laserRange: !IS_SIYI, cameraDetector: !IS_SIYI, cameraSdRecording: !IS_SIYI },
  videoMirrorX: gimbalVideoConfig.mirror_x !== false,
  controlGeometry: { width: GIMBAL_CALIB_WIDTH, height: GIMBAL_CALIB_HEIGHT },
  transport: GIMBAL_CONTROL_TRANSPORT,
  serialPort: GIMBAL_SERIAL_PORT,
  baudRate: GIMBAL_BAUD_RATE,
  udpHost: GIMBAL_UDP_HOST,
  udpPort: GIMBAL_UDP_PORT,
  mode: 'idle',
  lastCommand: 'idle',
  lastError: '',
  commandResponse: { ...gimbalLinkHealth },
  lastRx: null,
  feedback: null,
  limits: {
    yawMinDeg: GIMBAL_YAW_MIN_DEG,
    yawMaxDeg: GIMBAL_YAW_MAX_DEG,
    pitchMinDeg: GIMBAL_PITCH_MIN_DEG,
    pitchMaxDeg: GIMBAL_PITCH_MAX_DEG,
    pitchHomeFeedbackDeg: GIMBAL_PITCH_RATE_MIN_FEEDBACK_DEG
  },
  trackMode: 'face',
  beacon: {
    enabled: GIMBAL_BEACON_CONFIG.enabled !== false,
    dryRun: GIMBAL_BEACON_DRY_RUN,
    pitchControlEnabled: GIMBAL_BEACON_CONFIG.use_pitch !== false,
    pitchHoldDeg: asFiniteNumber(GIMBAL_BEACON_CONFIG.hold_pitch_deg, null),
    calibrationRequired: GIMBAL_BEACON_CONFIG.calibration_required === true,
    yawSourceScale: Number(GIMBAL_BEACON_CONFIG.yaw_source_scale || 1),
    pitchSourceScale: Number(GIMBAL_BEACON_CONFIG.pitch_source_scale || 1),
    yawOffsetDeg: Number(GIMBAL_BEACON_CONFIG.yaw_offset_deg || 0),
    pitchOffsetDeg: Number(GIMBAL_BEACON_CONFIG.pitch_offset_deg || 0),
    calibrationModel: GIMBAL_BEACON_CONFIG.extrinsic_3d && GIMBAL_BEACON_CONFIG.extrinsic_3d.enabled === true ? 'rigid_3d' : 'legacy_angular'
  },
  lastTarget: null,
  trackingActive: false,
  trackWorkerActive: false,
  trackStatus: { locked: false, status: 'idle', message: 'idle', detections: 0, updatedAt: null },
  videoSource: String(gimbalVideoConfig.source_url || '/api/gimbal/stream'),
  videoTransport: 'rtsp',
  videoInput: GIMBAL_VIDEO_INPUT,
  updatedAt: Date.now()
};
let gimbalBeaconCalibrationState = {
  active: false,
  status: 'idle',
  index: 0,
  total: 9,
  point: null,
  samples: [],
  result: null,
  resumeBeaconTracking: false,
  message: ''
};
let gimbalBeaconSourceGuard = null;
let gimbalBeaconAbsoluteCommand = { initialized: false, yawDeg: 0, pitchDeg: 0, updatedAt: 0 };
const GIMBAL_AUTO_CONNECT = gimbalConfig.auto_connect === true;
const GIMBAL_AUTO_HOME_ON_CONNECT = gimbalConfig.auto_home_on_connect === true;

function updateGimbalDiagnostics() {
  const now = Date.now();
  const feedbackUpdatedAt = Number(gimbalState.feedback && gimbalState.feedback.updatedAt) || 0;
  const feedbackFresh = Boolean(
    feedbackUpdatedAt &&
    gimbalState.feedback &&
    gimbalState.feedback.checksumValid !== false &&
    now - feedbackUpdatedAt <= HARDWARE_FEEDBACK_TIMEOUT_MS
  );
  const serialPresent = GIMBAL_CONTROL_TRANSPORT !== 'uart' || fs.existsSync(GIMBAL_SERIAL_PORT);
  const previousResponseStatus = gimbalLinkHealth.status;
  gimbalState.portOpen = Boolean(gimbalStream);
  const diagnostics = evaluateGimbalLink(gimbalLinkHealth, {
    serialPresent,
    portOpen: gimbalState.portOpen,
    feedbackFresh,
    now
  });
  gimbalState.connected = diagnostics.connected && (!IS_SIYI || feedbackFresh);
  gimbalState.linkStatus = IS_SIYI && !feedbackFresh && gimbalState.portOpen && diagnostics.linkStatus !== 'command_timeout' ? 'port_only' : diagnostics.linkStatus;
  gimbalState.commandResponse = { ...gimbalLinkHealth };

  if (GIMBAL_CONTROL_TRANSPORT === 'uart' && !serialPresent) {
    gimbalState.lastError = `${GIMBAL_SERIAL_PORT} not present; reboot after enabling UART3`;
    gimbalState.portOpen = false;
  } else if (diagnostics.error) {
    gimbalState.lastError = diagnostics.error;
  } else if (/^(No valid gimbal feedback|Gimbal did not respond)/.test(gimbalState.lastError)) {
    gimbalState.lastError = '';
  }
  if (previousResponseStatus !== 'timeout' && gimbalLinkHealth.status === 'timeout') {
    addLog('GIMBAL_ERR', diagnostics.error);
  }
}

function beginGimbalResponseCheck(command) {
  if (!gimbalStream) return;
  expectGimbalResponse(gimbalLinkHealth, command);
  gimbalState.commandResponse = { ...gimbalLinkHealth };
  if (/^(No valid gimbal feedback|Gimbal did not respond)/.test(gimbalState.lastError)) gimbalState.lastError = '';
}

function createDefaultImuCalibrationState() {
  return {
    active: false,
    mode: 'IDLE',
    status: 'IDLE',
    step: '',
    stepCode: null,
    instructions: 'Idle',
    progress: null,
    lastAckCommand: null,
    lastAckResult: '',
    updatedAt: null
  };
}

function listNetworkInterfaces() {
  try {
    return fs.readdirSync(NETWORK_CLASS_DIR).filter(Boolean);
  } catch (_error) {
    return [];
  }
}

function readInterfaceState(name) {
  if (!name) {
    return { interface: '', present: false, state: 'missing', online: false, type: 'unknown' };
  }

  const basePath = path.join(NETWORK_CLASS_DIR, name);
  if (!fs.existsSync(basePath)) {
    return { interface: name, present: false, state: 'missing', online: false, type: 'unknown' };
  }

  let state = 'unknown';
  try {
    state = fs.readFileSync(path.join(basePath, 'operstate'), 'utf8').trim() || 'unknown';
  } catch (_error) {
    state = 'unknown';
  }

  const isWireless = fs.existsSync(path.join(basePath, 'wireless')) || name.startsWith('wl') || name.startsWith('p2p');
  const isCan = name.startsWith('can');
  const isEthernet = name === PREFERRED_ETHERNET_INTERFACE || name.startsWith('eth') || name.startsWith('en');

  return {
    interface: name,
    present: true,
    state,
    online: state === 'up' || state === 'unknown' || state === 'dormant',
    type: isWireless ? 'wireless' : isCan ? 'can' : isEthernet ? 'ethernet' : 'other'
  };
}

function readInterfaceIPv4(name) {
  if (!name) {
    return '';
  }

  const interfaces = os.networkInterfaces();
  const entries = Array.isArray(interfaces[name]) ? interfaces[name] : [];
  const ipv4 = entries.find((entry) => entry && entry.family === 'IPv4' && entry.internal === false);
  return ipv4 && ipv4.address ? ipv4.address : '';
}

function buildAccessUrls(connectivity) {
  const urls = [];
  const seen = new Set();

  const candidates = [
    {
      label: 'wireless',
      ip: String((config.hotspot && config.hotspot.portal_ip) || ''),
      online: Boolean(connectivity && connectivity.wireless && connectivity.wireless.online)
    },
    {
      label: 'ethernet',
      ip: readInterfaceIPv4(connectivity && connectivity.ethernet && connectivity.ethernet.interface),
      online: Boolean(connectivity && connectivity.ethernet && connectivity.ethernet.online)
    }
  ];

  candidates.forEach((candidate) => {
    const ip = String(candidate.ip || '').trim();
    if (!candidate.online || !ip || seen.has(ip)) {
      return;
    }

    seen.add(ip);
    urls.push({
      label: candidate.label,
      ip,
      dashboardUrl: `http://${ip}:${WEB_PORT}`,
      cameraUrl: `http://${ip}:${WEB_PORT}/api/camera/stream`
    });
  });

  return urls;
}

function detectWirelessInterface() {
  const interfaces = listNetworkInterfaces();
  const wirelessInterfaces = interfaces.filter((name) => {
    const basePath = path.join(NETWORK_CLASS_DIR, name);
    return fs.existsSync(path.join(basePath, 'wireless')) || name.startsWith('wl') || name.startsWith('p2p');
  });

  const activeWireless = wirelessInterfaces.find((name) => readInterfaceState(name).online);
  if (activeWireless) {
    return activeWireless;
  }

  if (interfaces.includes(PREFERRED_WIRELESS_INTERFACE)) {
    return PREFERRED_WIRELESS_INTERFACE;
  }

  return wirelessInterfaces[0] || PREFERRED_WIRELESS_INTERFACE;
}

function detectEthernetInterface() {
  const interfaces = listNetworkInterfaces();
  if (interfaces.includes(PREFERRED_ETHERNET_INTERFACE)) {
    return PREFERRED_ETHERNET_INTERFACE;
  }

  const ethernetInterfaces = interfaces.filter((name) => name.startsWith('eth') || name.startsWith('en'));
  return ethernetInterfaces.find((name) => readInterfaceState(name).online)
    || ethernetInterfaces[0]
    || 'eth0';
}

function inspectHostname(hostname) {
  if (!hostname) {
    return { hostname: '', resolvable: false, assumed: false, isLocalName: false, matchesLocalHost: false };
  }

  const localHostname = String(os.hostname() || '').trim().toLowerCase();
  const normalized = String(hostname).trim().toLowerCase();
  const matchesLocalHost = normalized === localHostname || normalized === `${localHostname}.local`;

  if (hostname === 'localhost' || net.isIP(hostname)) {
    return { hostname, resolvable: true, assumed: true, isLocalName: hostname === 'localhost', matchesLocalHost };
  }

  const isLocalName = hostname.endsWith('.local');
  return {
    hostname,
    resolvable: false,
    assumed: false,
    isLocalName,
    matchesLocalHost
  };
}

function readConnectivityState() {
  const wireless = readInterfaceState(detectWirelessInterface());
  const ethernet = readInterfaceState(detectEthernetInterface());

  return {
    wireless: {
      ...wireless,
      ipv4: readInterfaceIPv4(wireless.interface)
    },
    ethernet: {
      ...ethernet,
      ipv4: readInterfaceIPv4(ethernet.interface)
    },
    can: readInterfaceState(CAN_INTERFACE)
  };
}

function readLocalVideoDevices() {
  const videoClassDir = '/sys/class/video4linux';

  try {
    return fs.readdirSync(videoClassDir)
      .filter((entry) => entry.startsWith('video'))
      .map((entry) => {
        const nameFile = path.join(videoClassDir, entry, 'name');
        let name = '';

        try {
          name = fs.readFileSync(nameFile, 'utf8').trim();
        } catch (_error) {
          name = '';
        }

        return {
          device: `/dev/${entry}`,
          name
        };
      });
  } catch (_error) {
    return [];
  }
}

function buildDirectCameraUrl(req, pathname) {
  const forwardedHost = String(req && req.headers && req.headers['x-forwarded-host'] || '').trim();
  const requestHost = String(req && req.get && req.get('host') || '').trim();
  const host = forwardedHost || requestHost;

  if (!host) {
    return '';
  }

  const parts = host.split(':');
  const hostname = parts[0] || host;
  const protocol = req && req.protocol === 'https' ? 'https' : 'http';
  return `${protocol}://${hostname}:${SNAPSHOT_PORT}${pathname}`;
}

const readLocalCameraHealth = createAsyncHealth(`http://127.0.0.1:${SNAPSHOT_PORT}/healthz`);

function readCameraState(connectivity, req = null) {
  const isLocalCameraTransport = String(cameraConfig.transport || '').trim().toLowerCase() === 'local';
  const directStreamUrl = isLocalCameraTransport ? '' : buildDirectCameraUrl(req, '/stream.mjpg');
  const directOpenUrl = isLocalCameraTransport ? '' : buildDirectCameraUrl(req, '/stream.mjpg');
  const sourceUrl = String(directStreamUrl || cameraConfig.source_url || `http://${MANTA_HOST}:8080/stream`);
  const openUrl = String(directOpenUrl || cameraConfig.open_url || `http://${MANTA_HOST}:8080`);
  const localVideoDevices = readLocalVideoDevices();
  const localCameraDevices = localVideoDevices.filter((entry) => entry.name && !entry.name.toLowerCase().includes('hdmirx'));
  const overlay = String(cameraConfig.overlay || '');
  const sensor = String(cameraConfig.sensor || 'camera');
  const port = String(cameraConfig.port || '');
  const localHealth = isLocalCameraTransport ? readLocalCameraHealth() : null;
  const isLocalProxySource = sourceUrl.startsWith('/');
  const usesDirectCameraUrl = Boolean(directStreamUrl);
  let hostname = '';

  try {
    hostname = new URL(sourceUrl).hostname;
  } catch (_error) {
    hostname = '';
  }

  const hostState = inspectHostname(hostname || MANTA_HOST);
  let reason = '';

  if (cameraConfig.enabled === false) {
    reason = 'Camera is disabled in config.';
  } else if (isLocalCameraTransport && localHealth && !localHealth.ok) {
    reason = localHealth.message || 'Local camera stream is not producing JPEG frames.';
  } else if (isLocalProxySource) {
    reason = 'Using the local camera proxy stream.';
  } else if (usesDirectCameraUrl) {
    reason = 'Using the direct camera stream.';
  } else if (localVideoDevices.length > 0 && localCameraDevices.length === 0) {
    reason = `Only ${localVideoDevices.map((entry) => entry.name || entry.device).join(', ')} is present. ${overlay ? `The configured overlay is ${overlay}. ` : ''}${port ? `${sensor.toUpperCase()} is configured for ${port.toUpperCase()}. ` : ''}On LubanCat camera setups the working MIPI node usually appears as rkisp_mainpath. In ubuntuEnv.txt the camera overlay must be appended to the overlays= line, not left as a standalone line. Then check the ribbon orientation, camera power, and reboot. If ${overlay || 'the configured overlay'} is not installed under /boot/firmware/dtbs/rockchip/overlay, the current kernel image does not yet provide this sensor profile.`;
  } else if (!(connectivity && connectivity.wireless && connectivity.wireless.online) && !(connectivity && connectivity.ethernet && connectivity.ethernet.online)) {
    reason = 'No active network link to Manta. Connect wlan0 or Ethernet first.';
  } else if (hostState.matchesLocalHost) {
    reason = `Camera host ${hostState.hostname || MANTA_HOST} points to this RK3588. Replace it with the real Manta IP or hostname.`;
  } else if (hostState.isLocalName) {
    reason = `Network link is up. If the image stays blank, ${hostState.hostname || MANTA_HOST} may not resolve on this link; use the Manta IP in camera.source_url.`;
  } else if (!hostState.resolvable) {
    reason = `Verify the camera host ${(hostState.hostname || MANTA_HOST)} or replace it with the Manta IP.`;
  } else {
    reason = 'Waiting for the camera stream response.';
  }

  return {
    enabled: cameraConfig.enabled !== false,
    label: String(cameraConfig.label || 'Manta Camera'),
    transport: String(cameraConfig.transport || CAN_INTERFACE),
    sensor: String(cameraConfig.sensor || ''),
    device: String(cameraConfig.device || 'auto'),
    overlay,
    canInterface: CAN_INTERFACE,
    sourceType: String(cameraConfig.source_type || 'image'),
    sourceUrl,
    openUrl,
    refreshMs: Number(cameraConfig.refresh_ms || 1500),
    online: cameraConfig.enabled !== false && (
      isLocalCameraTransport
        ? Boolean(localHealth && localHealth.ok)
        : Boolean((connectivity && connectivity.wireless && connectivity.wireless.online) || (connectivity && connectivity.ethernet && connectivity.ethernet.online))
    ),
    host: MANTA_HOST,
    hostState,
    localVideoDevices,
    localHealth,
    reason
  };
}

function refreshPeripheralState() {
  const connectivity = readConnectivityState();
  systemState.connectivity = connectivity;
  systemState.accessUrls = buildAccessUrls(connectivity);
  systemState.camera = readCameraState(connectivity);
}

const systemState = {
  isConnected: false,
  pixhawkStatus: 'disconnected',
  vehicleType: 'rover',
  telemetry: {
    position: { lat: 0, lon: 0, alt: 0, source: '', updatedAt: null },
    attitude: { roll: 0, pitch: 0, yaw: 0, yawRateDegS: 0 },
    velocity: { vx: 0, vy: 0, vz: 0 },
    ekf: { healthy: false, flags: 0, velocityVariance: null, positionHorizontalVariance: null, compassVariance: null, updatedAt: null, source: 'EKF_STATUS_REPORT' },
    battery: { voltage: 0, current: 0, percentage: 100 },
    servoOutputs: { ch1: 0, ch2: 0, ch3: 0, ch4: 0 },
    temperature: { hostBoard: null, flightController: null, motorLeft: null, motorRight: null },
    gps: {
      satellites: 0,
      hdop: 999,
      fixType: 0,
      latitude: 0,
      longitude: 0,
      altitude: 0,
      horizontalAccuracy: null,
      verticalAccuracy: null,
      groundSpeed: null,
      course: null,
      updatedAt: null
    },
    uwb: {
      online: false,
      fresh: false,
      distanceM: null,
      azimuthDeg: null,
      elevationDeg: null,
      coordinateSource: 'smoothed',
      controlSource: 'smoothed',
      elevationValid: false,
      elevationStatus: 'unverified_protocol_field',
      goodCount: 0,
      updatedAt: null,
      receiverCount: 0,
      observingReceiverCount: 0,
      activeReceiverIds: [],
      fusionMode: 'no_valid_receiver',
      bearingDisagreementDeg: null,
      sensors: [],
      source: 'TELEM1_TELEM2_NAMED_VALUE_FLOAT',
      filter: 'per_receiver_scalar_kalman_then_circular_fusion'
    },
    imuCalibration: createDefaultImuCalibrationState(),
    flightMode: 'MANUAL',
    systemStatus: 'STANDBY',
    armed: false
  },
  roverControl: {
    throttle: 0,
    steering: 0,
    leftPwm: PWM_CENTER,
    rightPwm: PWM_CENTER
  },
  uwbFollow: uwbFollowState,
  motorStatus: {
    ch1: PWM_CENTER, ch2: PWM_CENTER, ch3: PWM_CENTER, ch4: PWM_CENTER,
    ch5: PWM_CENTER, ch6: PWM_CENTER, ch7: PWM_CENTER, ch8: PWM_CENTER
  },
  hardware: {
    pixhawk: { online: false, status: 'offline', source: 'heartbeat', lastSeenAt: null },
    motors: {
      left: { online: false, outputOnline: false, status: 'offline', channel: ROVER_LEFT_CHANNEL, outputPwm: 0, outputUpdatedAt: null, feedbackUpdatedAt: null, feedbackSource: 'none' },
      right: { online: false, outputOnline: false, status: 'offline', channel: ROVER_RIGHT_CHANNEL, outputPwm: 0, outputUpdatedAt: null, feedbackUpdatedAt: null, feedbackSource: 'none' }
    },
    gimbal: { online: false, portOpen: false, status: 'offline', source: 'feedback', lastSeenAt: null }
  },
  connectivity: readConnectivityState(),
  accessUrls: [],
  camera: readCameraState(readConnectivityState()),
  vision: { active: false, detections: { w: 0, h: 0, rects: [], t: 0 } },
  logs: []
};

refreshPeripheralState();

app.use(rejectCrossOrigin);
app.use((_req, res, next) => {
  res.setHeader('X-Content-Type-Options', 'nosniff');
  res.setHeader('X-Frame-Options', 'SAMEORIGIN');
  res.setHeader('Referrer-Policy', 'no-referrer');
  res.setHeader(
    'Content-Security-Policy',
    "default-src 'self' data: blob:; connect-src 'self' ws: wss:; img-src 'self' data: blob:; media-src 'self' blob:; style-src 'self' 'unsafe-inline'; script-src 'self' 'unsafe-inline'; worker-src 'self' blob:"
  );
  next();
});
app.use(bodyParser.json({ limit: '1mb', inflate: false }));
app.use(bodyParser.urlencoded({ extended: true, limit: '64kb', parameterLimit: 100, inflate: false }));
controlAccess.installRoutes(app);
app.use('/api', controlAccess.middleware);
installCinematographyApi(app);
app.use('/api',modeMiddleware(experimentLive,refreshExperimentModes));
app.get('/api/experiments/live',(_req,res)=>res.json({success:true,data:experimentLive.snapshot()}));
for(const action of ['start','stop']){
  app.post('/api/experiments/'+action,(_req,res)=>{
    try {res.json({success:true,data:experimentJournal[action]()});}
    catch(error){
      if(action==='start'){
        experimentLive.writer.state='failed';
        experimentLive.alert('logger','LOG_WRITE_FAILED','error',error.message);
      }
      res.status(503).json({success:false,code:'LOGGER_UNAVAILABLE',message:error.message});
    }
  });
}
if(experimentConfigError){
  app.use('/api/experiments/sessions',(_req,res)=>res.status(503).json({success:false,code:'HISTORY_UNAVAILABLE',message:experimentConfigError}));
}else{
  installExperimentHistory(app,{projectRoot:PROJECT_ROOT,recordingsDir:RECORDINGS_DIR,loggerConfig:experimentLoggerConfig});
}
app.use('/api/gimbal/webrtc', createGimbalWebrtcProxy());

app.get('/api/diagnostics/wifi', (_req, res) => {
  res.set('Cache-Control', 'no-store').json({ success: true, timestamp: Date.now(), clients: wifiDelivery.diagnostics() });
});
app.get(['/', '/index.html'], (_req, res) => {
  res.setHeader('Cache-Control', 'no-store');
  res.sendFile(path.join(PROJECT_ROOT, 'frontend', 'mobile-preview-kimi-k26.html'));
});
app.use(express.static(path.join(PROJECT_ROOT, 'frontend')));

const uwbVisionService = installUwbVisionApi(app, {
  filename: process.env.MANTA_UWB_VISION_CONFIG || path.join(PROJECT_ROOT, 'data', 'uwb-vision.json'),
  model: String(gimbalConfig.swimmer?.weights || 'scripts/best.pt'),
  // A8 feedback is right-positive; fusion uses left-positive, bow-zero bearings.
  defaults: IS_SIYI ? { yawSign: -1 } : {},
  followInProgress: () => uwbFollowState.active || uwbFollowTransitionBusy || uwbAutoResume.pending,
  onFollowSourceChange: source => {
    const conflictingTracker = gimbalState.trackingActive && gimbalState.trackMode !== 'swimmer';
    if ((source === 'uwb+vision' && (conflictingTracker || isBeaconCalibrationActive()))
        || (source === 'uwb' && followFusionOwnsTracker)) stopGimbalTracking(true);
    experimentLive.modes({ follow_source: source });
    uwbFollowController.reset();
    intermittentUwbFollow.reset();
    lastUwbPointApproach.reset();
    uwbPathPlanner.planner.reset();
    systemState.telemetry.uwbPath = null;
  },
  getInputs: now => ({
    uwb: fusionBodyLeftUwb(sharedUwbControlTelemetry(now).uwb, {
      bearingSign: traditionalUwbFollowController.config.bearingSign,
      bearingScale: traditionalUwbFollowController.config.bearingScale,
      bearingOffsetDeg: traditionalUwbFollowController.config.bearingOffsetDeg
    }),
    ...swimmerVisionInputs(swimmerVisionSample, {
      mode: gimbalState.trackMode, trackingActive: gimbalState.trackingActive,
      workerActive: isGimbalTrackingActive(), locked: gimbalState.trackStatus.locked,
      connected: gimbalState.connected
    })
  })
});

experimentLive.modes({ follow_source: uwbVisionService.followSource });

const telemetryCsvBuffer = [];
let telemetryCsvFlushTimer = null;
const seenAlertLogs = new Set();

function asFiniteNumber(value, fallback = 0) {
  const numeric = Number(value);
  return Number.isFinite(numeric) ? numeric : fallback;
}

function isFreshTimestamp(value, timeoutMs = HARDWARE_FEEDBACK_TIMEOUT_MS) {
  const timestamp = Number(value) || 0;
  return Boolean(timestamp && Date.now() - timestamp <= timeoutMs);
}

function refreshHardwareState() {
  const hardware = systemState.hardware || {};
  const pixhawk = hardware.pixhawk || {};
  const pixhawkOnline = Boolean(systemState.isConnected && isFreshTimestamp(pixhawk.lastSeenAt));
  systemState.isConnected = pixhawkOnline;
  systemState.pixhawkStatus = pixhawkOnline ? 'connected' : 'disconnected';
  hardware.pixhawk = {
    ...pixhawk,
    online: pixhawkOnline,
    status: pixhawkOnline ? 'heartbeat' : 'offline',
    source: 'heartbeat'
  };

  const incomingMotors = hardware.motors || {};
  hardware.motors = {};
  for (const [side, channel] of [['left', ROVER_LEFT_CHANNEL], ['right', ROVER_RIGHT_CHANNEL]]) {
    const motor = incomingMotors[side] || {};
    const feedbackOnline = Boolean(pixhawkOnline && isFreshTimestamp(motor.feedbackUpdatedAt));
    const outputOnline = Boolean(
      pixhawkOnline &&
      isFreshTimestamp(motor.outputUpdatedAt) &&
      Number(motor.outputPwm) > 0
    );
    hardware.motors[side] = {
      ...motor,
      channel,
      online: feedbackOnline,
      outputOnline,
      status: feedbackOnline ? 'feedback' : outputOnline ? 'output_only' : 'offline',
      feedbackSource: feedbackOnline ? (motor.feedbackSource || 'esc_telemetry') : 'none'
    };
  }

  updateGimbalDiagnostics();
  hardware.gimbal = {
    online: Boolean(gimbalState.connected),
    portOpen: Boolean(gimbalState.portOpen),
    status: gimbalState.linkStatus,
    source: 'command_response_health',
    lastSeenAt: Number(gimbalState.feedback && gimbalState.feedback.updatedAt) || null
  };
  systemState.hardware = hardware;
  return hardware;
}

function mergeOptionalFiniteNumber(value, fallback = null) {
  if (value === null || typeof value === 'undefined' || value === '') {
    return fallback;
  }

  const numeric = Number(value);
  return Number.isFinite(numeric) ? numeric : fallback;
}

function mergeNullableFiniteNumber(source, key, fallback = null) {
  if (!source || !Object.prototype.hasOwnProperty.call(source, key)) {
    return fallback;
  }
  if (source[key] === null || source[key] === '') {
    return null;
  }
  return asFiniteNumber(source[key], fallback);
}

function clamp(value, min, max) {
  return Math.max(min, Math.min(max, value));
}

function parseGimbalByte(value, fallback = null) {
  if (value === null || typeof value === 'undefined' || value === '') return fallback;
  const text = String(value).trim();
  const numeric = text.toLowerCase().startsWith('0x') ? Number.parseInt(text.slice(2), 16) : Number(text);
  if (!Number.isFinite(numeric)) return fallback;
  return clamp(Math.round(numeric), 0, 255);
}

function toPwm(value) {
  return clamp(Math.round(value), PWM_MIN, PWM_MAX);
}

function normalizeCalibrationType(value) {
  const normalized = String(value || 'ACCEL').trim().toUpperCase();
  return normalized === 'LEVEL' ? 'LEVEL' : normalized === 'ACCEL' ? 'ACCEL' : '';
}

function calibrationAllowedError() {
  if (!systemState.isConnected) {
    return 'FCU is offline. IMU calibration cannot start.';
  }

  if (systemState.telemetry.armed) {
    return 'Disarm the rover before running IMU calibration.';
  }

  return '';
}

function addLog(level, message) {
  const normalizedLevel = String(level || 'INFO').toUpperCase();
  const normalizedMessage = String(message || '').trim();
  const alertLevel = normalizedLevel === 'WARNING' || normalizedLevel === 'ERROR' || normalizedLevel === 'CRITICAL';
  const alertKey = /\bUWB:\s*no frame\b/i.test(normalizedMessage)
    ? `${normalizedLevel}:FCU_UWB_NO_FRAME`
    : `${normalizedLevel}:${normalizedMessage}`;
  if (alertLevel && seenAlertLogs.has(alertKey)) {
    return null;
  }
  if (alertLevel) seenAlertLogs.add(alertKey);

  const timestamp = new Date().toISOString();
  const entry = { timestamp, level: normalizedLevel, message: normalizedMessage };

  systemState.logs.push(entry);
  if (systemState.logs.length > 1000) {
    systemState.logs = systemState.logs.slice(-1000);
  }

  try {
    fs.appendFile(SYSTEM_LOG_FILE, `[${timestamp}] [${level}] ${message}\n`, (error) => {
      if (error) console.error(`[Log] Failed to write log file: ${error.message}`);
    });
  } catch (error) {
    console.error(`[Log] Failed to write log file: ${error.message}`);
  }

  io.emit('log_entry', entry);
  console.log(`[${normalizedLevel}] ${normalizedMessage}`);
  return entry;
}

function emitTelemetryUpdate() {
  // Motor-output writes must not cause the following telemetry packet to be dropped.
  emitDashboardState('telemetry_update', systemState.telemetry);
}

function flushTelemetryCsv(force = false) {
  if (telemetryCsvBuffer.length === 0) {
    return;
  }

  if (telemetryCsvFlushTimer) {
    clearTimeout(telemetryCsvFlushTimer);
    telemetryCsvFlushTimer = null;
  }

  const lines = telemetryCsvBuffer.splice(0, telemetryCsvBuffer.length);
  const payload = `${lines.join('\n')}\n`;

  try {
    if (force) {
      fs.appendFileSync(FLIGHT_CSV_FILE, payload);
      return;
    }

    fs.appendFile(FLIGHT_CSV_FILE, payload, (error) => {
      if (error) {
        addLog('ERROR', `Failed to write telemetry CSV: ${error.message}`);
      }
    });
  } catch (error) {
    addLog('ERROR', `Failed to write telemetry CSV: ${error.message}`);
  }
}

function scheduleTelemetryCsvFlush() {
  if (telemetryCsvFlushTimer) {
    return;
  }

  telemetryCsvFlushTimer = setTimeout(() => {
    telemetryCsvFlushTimer = null;
    flushTelemetryCsv(false);
  }, 250);
}

function appendTelemetryCsv(telemetry) {
  const csvLine = [
    new Date().toISOString(),
    asFiniteNumber(telemetry.position.lat, 0).toFixed(7),
    asFiniteNumber(telemetry.position.lon, 0).toFixed(7),
    asFiniteNumber(telemetry.position.alt, 0).toFixed(2),
    asFiniteNumber(telemetry.attitude.roll, 0).toFixed(2),
    asFiniteNumber(telemetry.attitude.pitch, 0).toFixed(2),
    asFiniteNumber(telemetry.attitude.yaw, 0).toFixed(2),
    asFiniteNumber(telemetry.velocity.vx, 0).toFixed(2),
    asFiniteNumber(telemetry.velocity.vy, 0).toFixed(2),
    asFiniteNumber(telemetry.velocity.vz, 0).toFixed(2),
    asFiniteNumber(telemetry.battery.voltage, 0).toFixed(2),
    asFiniteNumber(telemetry.battery.current, 0).toFixed(2),
    asFiniteNumber(telemetry.battery.percentage, 0).toFixed(0),
    telemetry.flightMode,
    telemetry.armed ? '1' : '0'
  ].join(',');

  telemetryCsvBuffer.push(csvLine);
  if (telemetryCsvBuffer.length >= 20) {
    flushTelemetryCsv(false);
    return;
  }

  scheduleTelemetryCsvFlush();
}

function refreshExperimentModes(){
  experimentLive.modes({control_owner:experimentLive.mode.control_owner??'unknown',follow_active:!!uwbFollowState.active,follow_side:uwbFollowMode,follow_method:uwbTrackingMethod,
    follow_control_mode:uwbFollowState.controlMode??uwbFollowControlMode,
    gimbal_mode:gimbalState.trackingActive?gimbalState.trackMode:(gimbalState.mode==='idle'?'idle':gimbalState.mode||'idle')});
}
function sendMavlinkCommand(command, params = {}) {
  if(command==='ROVER_DRIVE'&&[params.throttle,params.steering].every(Number.isFinite)){
    const drive=normalizeRoverControl(params);
    experimentLive.local('motor_cmd',{cmd_left_pwm_us:drive.leftPwm,cmd_right_pwm_us:drive.rightPwm},
      {origin:params.reason??'manual',valid_for_ms:ROVER_COMMAND_TIMEOUT_MS});
  }
  if(command==='SET_MODE')params={...params,experiment_request_id:experimentLive.modeRequest('fc',String(params.mode).toUpperCase(),params.reason||'control')};
  const payload = { command, params, timestamp: Date.now() };
  const buffer = Buffer.from(JSON.stringify(payload));
  commandSocket.send(buffer, BRIDGE_COMMAND_PORT, BRIDGE_HOST, (error) => {
    if (error) {
      addLog('ERROR', `Failed to send bridge command ${command}: ${error.message}`);
    }
  });
}

function writeInt16LEClamped(buffer, offset, value, min, max) {
  const numeric = clamp(Math.round(asFiniteNumber(value, 0)), min, max);
  buffer.writeInt16LE(numeric, offset);
  return numeric;
}

function buildGimbalFrame(options = {}) {
  const frame = Buffer.alloc(GIMBAL_FRAME_LENGTH, 0);
  frame[0] = 0xfb;
  frame[1] = 0x2c;
  frame[2] = Number(options.command || 0) & 0xff;
  if (Number.isFinite(options.param1)) writeInt16LEClamped(frame, 3, options.param1, -32768, 32767);
  if (Number.isFinite(options.param2)) writeInt16LEClamped(frame, 5, options.param2, -32768, 32767);
  if (Number.isFinite(options.joystickCommand)) frame[37] = Number(options.joystickCommand) & 0xff;
  if (Number.isFinite(options.joystickX)) writeInt16LEClamped(frame, 38, options.joystickX, -32768, 32767);
  if (Number.isFinite(options.joystickY)) writeInt16LEClamped(frame, 40, options.joystickY, -32768, 32767);
  let checksum = 0;
  for (let index = 2; index <= 41; index += 1) checksum ^= frame[index];
  frame[42] = checksum & 0xff;
  frame[43] = 0xf0;
  return frame;
}

function buildGimbalJsonFrame(payloadText) {
  const payload = Buffer.from(String(payloadText || ''), 'ascii');
  const maxPayloadLength = 35;
  const payloadLength = Math.min(payload.length, maxPayloadLength);
  const frame = Buffer.alloc(GIMBAL_FRAME_LENGTH, 0);
  frame[0] = 0xfb;
  frame[1] = 0x2c;
  frame[2] = 0x90;
  frame.writeUInt16LE(payloadLength, 3);
  payload.copy(frame, 7, 0, payloadLength);
  let checksum = 0;
  for (let index = 2; index <= 41; index += 1) checksum ^= frame[index];
  frame[42] = checksum & 0xff;
  frame[43] = 0xf0;
  return { frame, payloadLength };
}

function emitGimbalState() {
  updateGimbalDiagnostics();
  gimbalState.lastRx = gimbalLastRx.updatedAt ? gimbalLastRx : null;
  gimbalState.updatedAt = Date.now();
  emitDashboardState('gimbal_state', { ...gimbalState });
}

function parseGimbalFeedbackFrames() {
  if (IS_SIYI) {
    const decoded = decodeSiyiPackets(gimbalFeedbackParseBuffer);
    gimbalFeedbackParseBuffer = decoded.remainder;
    for (const packet of decoded.packets) {
      const feedback = siyiGimbal.feedback(packet, gimbalState.feedback || {});
      if (feedback) {
        gimbalState.feedback = feedback;
        acceptGimbal(experimentLive,feedback,true,experimentCalibration,'a8/'+experimentLive.epoch+'/'+packet.sequence);
        acceptGimbalFeedback(gimbalLinkHealth, feedback.updatedAt);
      }
    }
    return;
  }
  while (gimbalFeedbackParseBuffer.length >= 2) {
    const headerIndex = gimbalFeedbackParseBuffer.indexOf(Buffer.from([0xfc, 0x2c]));
    if (headerIndex < 0) {
      gimbalFeedbackParseBuffer = gimbalFeedbackParseBuffer.subarray(Math.max(0, gimbalFeedbackParseBuffer.length - 1));
      return;
    }
    if (headerIndex > 0) gimbalFeedbackParseBuffer = gimbalFeedbackParseBuffer.subarray(headerIndex);
    if (gimbalFeedbackParseBuffer.length < 64) return;

    const frame = gimbalFeedbackParseBuffer.subarray(0, 64);
    if (frame[63] !== 0xf0) {
      gimbalFeedbackParseBuffer = gimbalFeedbackParseBuffer.subarray(1);
      continue;
    }
    if (frame[2] !== 0x01) {
      gimbalFeedbackParseBuffer = gimbalFeedbackParseBuffer.subarray(1);
      continue;
    }
    let checksum = 0;
    for (let index = 2; index <= 61; index += 1) checksum ^= frame[index];
    const checksumValid = (checksum & 0xff) === frame[62];
    const updatedAt = Date.now();
    const status2 = frame.readUInt16LE(6);
    gimbalState.feedback = {
      payloadType: frame[2],
      selfTest: frame[3],
      status: frame.readUInt16LE(4),
      status2,
      cameraRecording: Boolean(status2 & (1 << 4)),
      tfCardInserted: Boolean(status2 & (1 << 6)),
      servoMode: frame[8],
      yawDeg: frame.readInt16LE(9) / 100,
      pitchDeg: frame.readInt16LE(11) / 100,
      rollDeg: frame.readInt16LE(13) / 100,
      laserRangeM: frame.readUInt16LE(16),
      gyroYawDps: frame.readInt16LE(41) / 100,
      gyroPitchDps: frame.readInt16LE(43) / 100,
      gyroRollDps: frame.readInt16LE(45) / 100,
      displaySource: frame[47],
      digitalZoom: frame[48] / 10,
      checksumValid,
      updatedAt
    };
    if (checksumValid) {
      acceptGimbalFeedback(gimbalLinkHealth, updatedAt);
      acceptGimbal(experimentLive,gimbalState.feedback,false,experimentCalibration);
    }
    gimbalFeedbackParseBuffer = gimbalFeedbackParseBuffer.subarray(64);
  }
}

function rememberGimbalRx(data) {
  if (!data || data.length === 0) return;
  const chunk = Buffer.from(data);
  gimbalRxBuffer = Buffer.concat([gimbalRxBuffer, chunk]);
  if (gimbalRxBuffer.length > 8192) {
    gimbalRxBuffer = gimbalRxBuffer.subarray(gimbalRxBuffer.length - 8192);
  }
  gimbalFeedbackParseBuffer = Buffer.concat([gimbalFeedbackParseBuffer, chunk]);
  if (gimbalFeedbackParseBuffer.length > 4096) {
    gimbalFeedbackParseBuffer = gimbalFeedbackParseBuffer.subarray(gimbalFeedbackParseBuffer.length - 4096);
  }
  parseGimbalFeedbackFrames();
  gimbalLastRx = {
    ascii: chunk.toString('utf8').replace(/\0/g, ''),
    hex: chunk.toString('hex'),
    updatedAt: Date.now()
  };
  if (process.env.MANTA_LOG_GIMBAL_RX === '1') {
    addLog('GIMBAL_RX', gimbalLastRx.ascii || gimbalLastRx.hex);
  }
  emitGimbalState();
}

function openGimbalReadStream() {
  if (gimbalReadStream) return;
  try {
    gimbalReadStream = fs.createReadStream(GIMBAL_SERIAL_PORT, { flags: 'r' });
    gimbalReadStream.on('data', rememberGimbalRx);
    gimbalReadStream.on('error', (error) => {
      addLog('GIMBAL_ERR', `read stream: ${error.message}`);
      gimbalReadStream = null;
    });
    gimbalReadStream.on('close', () => {
      gimbalReadStream = null;
    });
  } catch (error) {
    addLog('GIMBAL_ERR', `open read stream: ${error.message}`);
  }
}

function configureGimbalSerial() {
  try {
    const child = spawn('stty', ['-F', GIMBAL_SERIAL_PORT, String(GIMBAL_BAUD_RATE), 'cs8', '-parenb', '-cstopb', '-ixon', '-ixoff', 'raw'], {
      stdio: 'ignore'
    });
    child.on('error', (error) => {
      gimbalState.lastError = `stty failed: ${error.message}`;
      addLog('GIMBAL_ERR', gimbalState.lastError);
      emitGimbalState();
    });
  } catch (error) {
    gimbalState.lastError = `stty failed: ${error.message}`;
    addLog('GIMBAL_ERR', gimbalState.lastError);
  }
}

function startSiyiPolling() {
  if (!IS_SIYI) return;
  clearInterval(siyiPollTimer);
  let lastConfigAt = 0;
  const poll = () => {
    if (!gimbalStream || !gimbalState.enabled) return;
    try {
      if (Date.now() - lastConfigAt >= 1000) {
        gimbalStream.write(siyiGimbal.packet(0x0a));
        lastConfigAt = Date.now();
      }
      gimbalStream.write(siyiGimbal.packet(0x0d));
    } catch (error) { addLog('GIMBAL_ERR', `SIYI feedback poll: ${error.message}`); }
  };
  siyiPollTimer = setInterval(poll, 100);
  poll();
}

function writeGimbalWireFrame(frame) {
  if (!IS_SIYI) {
    const result=gimbalStream.write(frame);
    if(experimentCalibration.gimbal_pitch_down_positive===true){
      const values=frame[2]===0x72?{gimbal_cmd_yaw_deg:frame.readInt16LE(3)/100,gimbal_cmd_pitch_deg:-frame.readInt16LE(5)/100}:
        frame[2]===0&&frame[37]===0x70?{gimbal_cmd_yaw_rate_deg_s:frame.readInt16LE(38),gimbal_cmd_pitch_rate_deg_s:-frame.readInt16LE(40)}:null;
      if(values)experimentLive.local('gimbal_cmd',values,{protocol:'serial'});
    }
    return result;
  }
  for (const packet of siyiGimbal.translate(frame, gimbalState.feedback)) {
    gimbalStream.write(packet);
    const op=packet[7], opts=gimbalConfig.siyi||{};
    if(op===0x0e){
      const pitch=packet.readInt16LE(10)/10;
      experimentLive.local('gimbal_cmd',{gimbal_cmd_yaw_deg:packet.readInt16LE(8)/10,gimbal_cmd_pitch_deg:siyiGimbal.mounting===2?-pitch:pitch},{protocol:'siyi'});
    }else if(op===0x07){
      const gain=Number(opts.rate_units_per_dps??1);
      if(gain>0)experimentLive.local('gimbal_cmd',{gimbal_cmd_yaw_rate_deg_s:packet.readInt8(8)/gain,gimbal_cmd_pitch_rate_deg_s:packet.readInt8(9)/gain},{protocol:'siyi',rate_units_per_dps:gain});
    }
  }
  return true;
}

function finishGimbalControlOpen(description, options = {}) {
  resetGimbalLinkHealth(gimbalLinkHealth);
  gimbalState.portOpen = true;
  gimbalState.connected = true;
  gimbalState.lastError = '';
  addLog('GIMBAL', description);
  if (options.readSerial) openGimbalReadStream();
  startSiyiPolling();
  emitGimbalState();
  if (gimbalPendingHomeSource) {
    const pendingSource = gimbalPendingHomeSource;
    gimbalPendingHomeSource = '';
    sendGimbalHome(pendingSource);
  }
  if (GIMBAL_AUTO_HOME_ON_CONNECT) sendGimbalHome('connect');
}

function reportGimbalUdpError(error) {
  const message = `UDP control ${GIMBAL_UDP_HOST}:${GIMBAL_UDP_PORT}: ${error.message}`;
  const socket = gimbalUdpSocket;
  gimbalUdpSocket = null;
  gimbalStream = null;
  if (socket) {
    try { socket.close(); } catch (_) {}
  }
  gimbalState.connected = false;
  gimbalState.portOpen = false;
  gimbalState.lastError = message;
  addLog('GIMBAL_ERR', message);
  emitGimbalState();
}

function openGimbalUdp() {
  const socket = dgram.createSocket('udp4');
  const writer = {
    write(frame) {
      if (gimbalUdpSocket !== socket) throw new Error('Gimbal UDP socket is closed');
      socket.send(frame, GIMBAL_UDP_PORT, GIMBAL_UDP_HOST, (error) => {
        if (error) reportGimbalUdpError(error);
      });
      return true;
    },
    end() {
      try { socket.close(); } catch (_) {}
    }
  };

  gimbalUdpSocket = socket;
  gimbalStream = writer;
  socket.on('message', (data, remote) => {
    if (remote.address === GIMBAL_UDP_HOST && remote.port === GIMBAL_UDP_PORT) rememberGimbalRx(data);
  });
  socket.on('error', reportGimbalUdpError);
  socket.on('close', () => {
    if (gimbalUdpSocket !== socket) return;
    gimbalUdpSocket = null;
    if (gimbalStream === writer) gimbalStream = null;
    gimbalState.connected = false;
    gimbalState.portOpen = false;
    emitGimbalState();
  });
  finishGimbalControlOpen(`UDP control ready ${GIMBAL_UDP_HOST}:${GIMBAL_UDP_PORT}`);
  return true;
}

function openGimbalPort(source = 'auto') {
  if (!gimbalState.enabled) {
    gimbalState.lastError = 'Gimbal disabled in config';
    emitGimbalState();
    return false;
  }
  if (source === 'auto' && !GIMBAL_AUTO_CONNECT) {
    gimbalState.lastError = 'Gimbal auto-connect disabled; press Connect to open control transport';
    emitGimbalState();
    return false;
  }
  if (gimbalStream) return true;
  try {
    if (GIMBAL_CONTROL_TRANSPORT === 'udp') return openGimbalUdp();
    configureGimbalSerial();
    gimbalStream = fs.createWriteStream(GIMBAL_SERIAL_PORT, { flags: 'w' });
    gimbalStream.on('open', () => {
      finishGimbalControlOpen(`Serial opened ${GIMBAL_SERIAL_PORT} @ ${GIMBAL_BAUD_RATE}`, { readSerial: true });
    });
    gimbalStream.on('error', (error) => {
      gimbalState.connected = false;
      gimbalState.portOpen = false;
      gimbalState.lastError = error.message;
      addLog('GIMBAL_ERR', error.message);
      emitGimbalState();
      gimbalStream = null;
    });
    gimbalStream.on('close', () => {
      gimbalState.connected = false;
      gimbalState.portOpen = false;
      gimbalStream = null;
      emitGimbalState();
    });
    return true;
  } catch (error) {
    gimbalState.connected = false;
    gimbalState.portOpen = false;
    gimbalState.lastError = error.message;
    addLog('GIMBAL_ERR', error.message);
    emitGimbalState();
    return false;
  }
}

function writeGimbalFrame(frame) {
  const limited = limitOutgoingGimbalFrame(frame, {
    yawMinDeg: GIMBAL_YAW_MIN_DEG,
    yawMaxDeg: GIMBAL_YAW_MAX_DEG,
    pitchMinDeg: GIMBAL_PITCH_MIN_DEG,
    pitchMaxDeg: GIMBAL_PITCH_MAX_DEG,
    ratePitchMinDeg: GIMBAL_PITCH_RATE_MIN_FEEDBACK_DEG,
    softLimitBrakeDeg: GIMBAL_SOFT_LIMIT_BRAKE_DEG,
    feedback: gimbalState.feedback
  });
  gimbalLastFrame = limited.frame;
  if (!gimbalTxEnabled) return false;
  if (!gimbalState.enabled || !gimbalStream) return false;
  try {
    writeGimbalWireFrame(limited.frame);
    return true;
  } catch (error) {
    gimbalState.lastError = error.message;
    addLog('GIMBAL_ERR', error.message);
    emitGimbalState();
    return false;
  }
}

function writeGimbalFrameBurst(frame, count = 1) {
  if (!gimbalState.enabled || !gimbalStream) return false;
  try {
    const limited = limitOutgoingGimbalFrame(frame, {
      yawMinDeg: GIMBAL_YAW_MIN_DEG,
      yawMaxDeg: GIMBAL_YAW_MAX_DEG,
      pitchMinDeg: GIMBAL_PITCH_MIN_DEG,
      pitchMaxDeg: GIMBAL_PITCH_MAX_DEG,
      ratePitchMinDeg: GIMBAL_PITCH_RATE_MIN_FEEDBACK_DEG,
      softLimitBrakeDeg: GIMBAL_SOFT_LIMIT_BRAKE_DEG,
      feedback: gimbalState.feedback
    });
    for (let index = 0; index < count; index += 1) {
      writeGimbalWireFrame(limited.frame);
    }
    return true;
  } catch (error) {
    gimbalState.lastError = error.message;
    addLog('GIMBAL_ERR', error.message);
    emitGimbalState();
    return false;
  }
}

function disconnectGimbalPort() {
  clearInterval(siyiPollTimer);
  siyiPollTimer = null;
  stopGimbalTracking(false);
  gimbalPendingHomeSource = '';
  gimbalHoldUntil = 0;
  gimbalLastFrame = buildGimbalFrame();
  gimbalLastRateX = 0;
  gimbalLastRateY = 0;
  gimbalTrackDesiredRateX = 0;
  gimbalTrackDesiredRateY = 0;
  gimbalTrackRateAccelX = 0;
  gimbalTrackRateAccelY = 0;
  gimbalTrackTarget = null;
  gimbalTrackHolding = true;
  gimbalTrackLastTargetAt = 0;
  gimbalStopFramesRemaining = 0;
  if (gimbalCommandTimer) {
    clearInterval(gimbalCommandTimer);
    gimbalCommandTimer = null;
  }
  if (gimbalStream) {
    try { gimbalStream.end(); } catch (_) {}
    gimbalStream = null;
  }
  gimbalUdpSocket = null;
  if (gimbalReadStream) {
    try { gimbalReadStream.destroy(); } catch (_) {}
    gimbalReadStream = null;
  }
  gimbalState.connected = false;
  gimbalState.portOpen = false;
  resetGimbalLinkHealth(gimbalLinkHealth);
  gimbalState.commandResponse = { ...gimbalLinkHealth };
  gimbalState.mode = 'idle';
  gimbalState.lastCommand = 'disconnected';
  emitGimbalState();
}

function smoothStep01(value) {
  const x = clamp(value, 0, 1);
  return x * x * (3 - 2 * x);
}

function applyGimbalSoftLimit(rate, angleDeg, minDeg, maxDeg) {
  if (!Number.isFinite(angleDeg) || !Number.isFinite(rate) || rate === 0) return rate;
  const brakeDeg = Math.max(
    GIMBAL_SOFT_LIMIT_BRAKE_DEG,
    clamp(Math.abs(rate) * 0.12 + 1.2, 1.5, 10)
  );
  if (rate > 0) {
    const remaining = maxDeg - angleDeg;
    if (remaining <= 0) return 0;
    if (remaining < brakeDeg) return rate * smoothStep01(remaining / brakeDeg);
  } else {
    const remaining = angleDeg - minDeg;
    if (remaining <= 0) return 0;
    if (remaining < brakeDeg) return rate * smoothStep01(remaining / brakeDeg);
  }
  return rate;
}

function limitGimbalTrackRates(rateX, rateY) {
  const feedback = gimbalState.feedback;
  const age = Date.now() - feedback?.updatedAt;
  if (feedback?.checksumValid !== true || !Number.isFinite(feedback.yawDeg)
    || !Number.isFinite(feedback.pitchDeg) || !Number.isFinite(age) || age < 0 || age > 300) {
    return { x: 0, y: 0, limited: rateX !== 0 || rateY !== 0 };
  }
  const x = applyGimbalSoftLimit(rateX, feedback.yawDeg, GIMBAL_YAW_MIN_DEG, GIMBAL_YAW_MAX_DEG);
  const y = applyGimbalSoftLimit(rateY, feedback.pitchDeg, GIMBAL_PITCH_MIN_DEG, GIMBAL_PITCH_MAX_DEG);
  return { x, y, limited: x !== rateX || y !== rateY };
}

function stabilizeBeaconUwb(now, uwb) {
  if (!uwb || !uwb.online || !uwb.fresh || !Number.isFinite(uwb.azimuthDeg) || !Number.isFinite(uwb.relativeXM) || !Number.isFinite(uwb.relativeYM)) {
    return { ...(uwb || {}), online: false, fresh: false };
  }
  // The bridge owns measurement filtering. Preserve the admitted observation
  // and its clock on every read; actuator limits belong to command slew below.
  return uwb;
}

// Keep vessel following and gimbal beacon tracking on the same guarded UWB
// solution.  This prevents one path from accepting a fused target while the
// other path still reports a stale/invalid raw sample.
function sharedUwbControlTelemetry(now = Date.now(), forFollow = false) {
  const telemetry = {
    ...systemState.telemetry,
    uwb: { ...stabilizeBeaconUwb(now, systemState.telemetry.uwb), directControl: directUwbGuidance }
  };
  if (!forFollow) return telemetry;
  return withFollowBearing(telemetry, uwbVisionService.guidance(now), now, uwbFollowController.config.uwbTimeoutMs);
}

function setBeaconAbsoluteCommand(yawDeg, pitchDeg, now = Date.now()) {
  gimbalBeaconAbsoluteCommand = {
    initialized: true,
    yawDeg: normalizeAngleDeg(clamp(Number(yawDeg) || 0, GIMBAL_YAW_MIN_DEG, GIMBAL_YAW_MAX_DEG)),
    pitchDeg: clamp(Number(pitchDeg) || 0, GIMBAL_PITCH_MIN_DEG, GIMBAL_PITCH_MAX_DEG),
    updatedAt: Number(now)
  };
  return gimbalBeaconAbsoluteCommand;
}

function slewBeaconAbsoluteCommand(result, now) {
  if (!gimbalBeaconAbsoluteCommand.initialized) {
    const feedback = gimbalState.feedback || {};
    const feedbackFresh = feedback.checksumValid !== false && Number(feedback.updatedAt) > 0 && now - Number(feedback.updatedAt) <= 500;
    setBeaconAbsoluteCommand(feedbackFresh ? feedback.yawDeg : 0, feedbackFresh ? feedback.pitchDeg : 0, now - GIMBAL_COMMAND_INTERVAL_MS);
  }
  const dt = clamp((now - gimbalBeaconAbsoluteCommand.updatedAt) / 1000, 0.001, 0.1);
  const yawTarget = clamp(Number(result.targetYawDeg), GIMBAL_YAW_MIN_DEG, GIMBAL_YAW_MAX_DEG);
  const pitchTarget = clamp(Number(result.targetPitchDeg), GIMBAL_PITCH_MIN_DEG, GIMBAL_PITCH_MAX_DEG);
  // A bounded pan axis cannot take a wrapped shortcut through its hard stop.
  const yawErrorDeg = yawTarget - gimbalBeaconAbsoluteCommand.yawDeg;
  const pitchErrorDeg = pitchTarget - gimbalBeaconAbsoluteCommand.pitchDeg;
  const yawStep = Math.abs(yawErrorDeg) <= Number(result.yawDeadbandDeg || 0)
    ? 0
    : clamp(yawErrorDeg, -Number(result.maxYawRateDps) * dt, Number(result.maxYawRateDps) * dt);
  const pitchStep = Math.abs(pitchErrorDeg) <= Number(result.pitchDeadbandDeg || 0)
    ? 0
    : clamp(pitchErrorDeg, -Number(result.maxPitchRateDps) * dt, Number(result.maxPitchRateDps) * dt);
  const next = setBeaconAbsoluteCommand(
    gimbalBeaconAbsoluteCommand.yawDeg + yawStep,
    gimbalBeaconAbsoluteCommand.pitchDeg + pitchStep,
    now
  );
  return {
    ...next,
    rateX: yawStep / dt,
    rateY: pitchStep / dt,
    yawErrorDeg,
    pitchErrorDeg
  };
}

function computeGimbalBeaconDesiredRate(now) {
  const guardedUwb = stabilizeBeaconUwb(now, systemState.telemetry.uwb);
  const result = computeBeaconControl({
    now,
    uwb: guardedUwb,
    feedback: gimbalState.feedback || {},
    config: GIMBAL_BEACON_CONFIG,
    limits: { yawMinDeg: GIMBAL_YAW_MIN_DEG, yawMaxDeg: GIMBAL_YAW_MAX_DEG,
      pitchMinDeg: GIMBAL_PITCH_MIN_DEG, pitchMaxDeg: GIMBAL_PITCH_MAX_DEG }
  });
  if (!result.valid) {
    const message = result.reason === 'gimbal_feedback_stale'
      ? 'Gimbal feedback stale'
      : result.reason === 'uwb_distance_unavailable' ? 'UWB distance unavailable' : 'UWB signal stale';
    const target = {
      locked: false,
      status: result.reason,
      mode: 'beacon',
      message,
      dryRun: GIMBAL_BEACON_DRY_RUN,
      uwbAgeMs: Number.isFinite(result.uwbAgeMs) ? Math.round(result.uwbAgeMs) : null,
      feedbackAgeMs: Number.isFinite(result.feedbackAgeMs) ? Math.round(result.feedbackAgeMs) : null,
      updatedAt: now
    };
    gimbalState.lastTarget = target;
    gimbalState.trackStatus = target;
    return { x: 0, y: 0, gated: true, stale: true, reason: result.reason };
  }

  if (result.controlMode === 'absolute_angle') {
    const command = slewBeaconAbsoluteCommand(result, now);
    const target = {
      locked: true,
      status: GIMBAL_BEACON_DRY_RUN ? 'dry_run' : 'track',
      mode: 'beacon',
      controlMode: 'absolute_angle',
      message: GIMBAL_BEACON_DRY_RUN ? 'UWB BEACON DRY RUN' : result.pitchHeld ? '水平追踪；俯仰固定水平' : 'UWB BEACON LOCKED',
      pitchHeld: Boolean(result.pitchHeld),
      dryRun: GIMBAL_BEACON_DRY_RUN,
      azimuthDeg: result.azimuthDeg,
      elevationDeg: result.elevationDeg,
      distanceM: result.distanceM,
      calibrationModel: result.calibrationModel,
      targetYawDeg: result.targetYawDeg,
      targetPitchDeg: result.targetPitchDeg,
      commandYawDeg: command.yawDeg,
      commandPitchDeg: command.pitchDeg,
      limited: Boolean(result.limited),
      errorYawDeg: command.yawErrorDeg,
      errorPitchDeg: command.pitchErrorDeg,
      proposedRateX: command.rateX,
      proposedRateY: command.rateY,
      uwbAgeMs: Math.round(result.uwbAgeMs),
      feedbackRequired: Boolean(result.feedbackRequired),
      updatedAt: now
    };
    gimbalState.lastTarget = target;
    gimbalState.trackStatus = target;
    return {
      x: command.rateX,
      y: command.rateY,
      absoluteAngle: true,
      commandYawDeg: command.yawDeg,
      commandPitchDeg: command.pitchDeg,
      gated: GIMBAL_BEACON_DRY_RUN,
      stale: false,
      dryRun: GIMBAL_BEACON_DRY_RUN
    };
  }

  const limited = limitGimbalTrackRates(result.rateX, result.rateY);
  const target = {
    locked: true,
    status: GIMBAL_BEACON_DRY_RUN ? 'dry_run' : 'track',
    mode: 'beacon',
    message: GIMBAL_BEACON_DRY_RUN ? 'UWB BEACON DRY RUN' : result.pitchHeld ? '水平追踪；俯仰固定水平' : 'UWB BEACON LOCKED',
      pitchHeld: Boolean(result.pitchHeld),
    dryRun: GIMBAL_BEACON_DRY_RUN,
    azimuthDeg: result.azimuthDeg,
    elevationDeg: result.elevationDeg,
    targetYawDeg: result.targetYawDeg,
    targetPitchDeg: result.targetPitchDeg,
    errorYawDeg: result.yawErrorDeg,
    errorPitchDeg: result.pitchErrorDeg,
    proposedRateX: limited.x,
    proposedRateY: limited.y,
    uwbAgeMs: Math.round(result.uwbAgeMs),
    feedbackAgeMs: Math.round(result.feedbackAgeMs),
    limited: limited.limited,
    updatedAt: now
  };
  gimbalState.lastTarget = target;
  gimbalState.trackStatus = target;
  return {
    x: GIMBAL_BEACON_DRY_RUN ? 0 : limited.x,
    y: GIMBAL_BEACON_DRY_RUN ? 0 : limited.y,
    gated: GIMBAL_BEACON_DRY_RUN,
    stale: false,
    limited: limited.limited,
    dryRun: GIMBAL_BEACON_DRY_RUN
  };
}

function computeActiveGimbalDesiredRate(now) {
  return gimbalState.trackMode === 'beacon'
    ? computeGimbalBeaconDesiredRate(now)
    : computeGimbalTrackDesiredRate(now);
}

function computeGimbalTrackDesiredRate(now) {
  if (!gimbalTrackTarget || !gimbalTrackLastTargetAt) {
    return { x: 0, y: 0, gated: true, stale: true };
  }
  const ageMs = now - gimbalTrackLastTargetAt;
  if (ageMs > GIMBAL_TRACK_TARGET_TIMEOUT_MS) {
    return { x: 0, y: 0, gated: true, stale: true };
  }

  const detectorAgeMs = Math.max(0, asFiniteNumber(gimbalTrackTarget.detectorAgeMs, 0));
  const targetSpeed = Math.hypot(gimbalTrackTarget.vx, gimbalTrackTarget.vy);
  const speedLeadMix = smoothStep01(targetSpeed / GIMBAL_TRACK_FAST_SPEED_PX_S);
  const leadMs = clamp(
    ageMs
      + GIMBAL_TRACK_LATENCY_LEAD_MS
      + detectorAgeMs * GIMBAL_TRACK_DETECTOR_AGE_LEAD
      + GIMBAL_TRACK_SPEED_LEAD_MS * speedLeadMix,
    0,
    GIMBAL_TRACK_PREDICTION_MS
  );
  const predictionSeconds = leadMs / 1000;
  const predictedX = clamp(gimbalTrackTarget.x + gimbalTrackTarget.vx * predictionSeconds, -GIMBAL_MAX_PIXEL_X, GIMBAL_MAX_PIXEL_X);
  const predictedY = clamp(gimbalTrackTarget.y + gimbalTrackTarget.vy * predictionSeconds, -GIMBAL_MAX_PIXEL_Y, GIMBAL_MAX_PIXEL_Y);
  const faceMode = gimbalState.trackMode === 'face';
  const holdEnterX = faceMode ? GIMBAL_FACE_TRACK_HOLD_ENTER_X_PX : GIMBAL_TRACK_HOLD_ENTER_X_PX;
  const holdEnterY = faceMode ? GIMBAL_FACE_TRACK_HOLD_ENTER_Y_PX : GIMBAL_TRACK_HOLD_ENTER_Y_PX;
  const holdExitX = faceMode ? GIMBAL_FACE_TRACK_HOLD_EXIT_X_PX : GIMBAL_TRACK_HOLD_EXIT_X_PX;
  const holdExitY = faceMode ? GIMBAL_FACE_TRACK_HOLD_EXIT_Y_PX : GIMBAL_TRACK_HOLD_EXIT_Y_PX;
  const error = Math.max(Math.abs(predictedX), Math.abs(predictedY));
  const inHoldEnterZone = Math.abs(predictedX) <= holdEnterX
    && Math.abs(predictedY) <= holdEnterY;
  const outsideHoldExitZone = Math.abs(predictedX) >= holdExitX
    || Math.abs(predictedY) >= holdExitY;

  if (gimbalTrackHolding) {
    if (outsideHoldExitZone || targetSpeed >= GIMBAL_TRACK_HOLD_EXIT_SPEED_PX_S) {
      gimbalTrackHolding = false;
    }
  } else if (inHoldEnterZone && targetSpeed <= GIMBAL_TRACK_HOLD_ENTER_SPEED_PX_S) {
    gimbalTrackHolding = true;
  }
  if (gimbalTrackHolding) {
    return { x: 0, y: 0, gated: true, predictedX, predictedY, targetSpeed, stale: false };
  }

  function softError(value, holdEnter) {
    const deadband = holdEnter * 0.65;
    return Math.abs(value) <= deadband ? 0 : Math.sign(value) * (Math.abs(value) - deadband);
  }
  const activeX = softError(predictedX, holdEnterX);
  const activeY = softError(predictedY, holdEnterY);
  const angles = gimbalAnglesFromPixelDelta(activeX, activeY);
  const holdExit = Math.max(holdExitX, holdExitY);
  const gainMix = smoothStep01((error - holdExit) / Math.max(1, GIMBAL_TRACK_FAST_ZONE_PX - holdExit));
  const angleGain = GIMBAL_TRACK_NEAR_GAIN + (GIMBAL_TRACK_FAR_GAIN - GIMBAL_TRACK_NEAR_GAIN) * gainMix;
  const quality = Number.isFinite(gimbalTrackTarget.flowQuality) ? clamp(gimbalTrackTarget.flowQuality, 0, 1) : 1;
  const coastScale = gimbalTrackTarget.coasting ? 0.30 : 1;
  const feedforwardScale = GIMBAL_TRACK_FEEDFORWARD_GAIN * coastScale * (0.35 + 0.65 * quality);
  const yawVelocityDps = Math.atan2(gimbalTrackTarget.vx, Math.max(GIMBAL_CALIB_FX, 1)) * 180 / Math.PI;
  const pitchVelocityDps = Math.atan2(gimbalTrackTarget.vy, Math.max(GIMBAL_CALIB_FY, 1)) * 180 / Math.PI;
  const feedback = gimbalState.feedback;
  const feedbackFresh = feedback && feedback.checksumValid && now - feedback.updatedAt <= 300;
  const gyroYawDps = feedbackFresh ? asFiniteNumber(feedback.gyroYawDps, 0) : 0;
  const gyroPitchDps = feedbackFresh ? asFiniteNumber(feedback.gyroPitchDps, 0) : 0;
  let rateX = angles.yawDeg * angleGain + yawVelocityDps * feedforwardScale - gyroYawDps * GIMBAL_TRACK_GYRO_DAMPING;
  let rateY = angles.pitchDeg * angleGain + pitchVelocityDps * feedforwardScale - gyroPitchDps * GIMBAL_TRACK_GYRO_DAMPING;
  const rateMagnitude = Math.hypot(rateX, rateY);
  if (rateMagnitude > GIMBAL_MAX_RATE_DPS) {
    rateX *= GIMBAL_MAX_RATE_DPS / rateMagnitude;
    rateY *= GIMBAL_MAX_RATE_DPS / rateMagnitude;
  }
  const limited = limitGimbalTrackRates(rateX, rateY);
  rateX = limited.x;
  rateY = limited.y;
  if (gimbalTrackTarget.coasting) {
    const recoveryProgress = clamp(gimbalTrackTarget.predictionAgeMs / GIMBAL_TRACK_RECOVERY_MS, 0, 1);
    const recoveryRateLimit = GIMBAL_TRACK_PREDICTION_MAX_RATE_DPS * (1 - recoveryProgress * 0.65);
    const recoveryMagnitude = Math.hypot(rateX, rateY);
    if (recoveryMagnitude > recoveryRateLimit) {
      rateX *= recoveryRateLimit / recoveryMagnitude;
      rateY *= recoveryRateLimit / recoveryMagnitude;
    }
  }
  return {
    x: rateX,
    y: rateY,
    gated: false,
    predictedX,
    predictedY,
    targetSpeed,
    detectorAgeMs,
    leadMs,
    angleGain,
    limited: limited.limited,
    stale: false
  };
}

function advanceGimbalTrackAxis(currentRate, currentAccel, desiredRate, dt) {
  const braking = Math.abs(currentRate) > 0.5
    && (Math.sign(desiredRate) !== Math.sign(currentRate) || Math.abs(desiredRate) < Math.abs(currentRate));
  const accelLimit = braking ? GIMBAL_TRACK_BRAKE_ACCEL_DPS2 : GIMBAL_TRACK_MAX_ACCEL_DPS2;
  const jerkLimit = braking ? GIMBAL_TRACK_BRAKE_JERK_DPS3 : GIMBAL_TRACK_MAX_JERK_DPS3;
  const targetAccel = clamp(
    (desiredRate - currentRate) / GIMBAL_TRACK_RESPONSE_SECONDS,
    -accelLimit,
    accelLimit
  );
  const maxAccelStep = jerkLimit * dt;
  let accel = currentAccel + clamp(targetAccel - currentAccel, -maxAccelStep, maxAccelStep);
  let rate = currentRate + accel * dt;
  if ((desiredRate - currentRate) * (desiredRate - rate) <= 0) {
    rate = desiredRate;
    accel = 0;
  }
  if (Math.abs(desiredRate) < 0.01 && Math.abs(rate) < 0.35) {
    rate = 0;
    accel = 0;
  }
  if (GIMBAL_TRACK_OUTPUT_DEADBAND_DPS > 0
    && Math.abs(desiredRate) < GIMBAL_TRACK_OUTPUT_DEADBAND_DPS
    && Math.abs(rate) < GIMBAL_TRACK_OUTPUT_DEADBAND_DPS) {
    rate = 0;
    accel = 0;
  }
  return { rate, accel };
}

function resetGimbalTrackMotionState() {
  gimbalTrackDesiredRateX = 0;
  gimbalTrackDesiredRateY = 0;
  gimbalTrackRateAccelX = 0;
  gimbalTrackRateAccelY = 0;
  gimbalTrackFilteredVx = 0;
  gimbalTrackFilteredVy = 0;
  gimbalTrackLastMovingDesiredX = 0;
  gimbalTrackLastMovingDesiredY = 0;
  gimbalTrackCounterBrakeUntil = 0;
  gimbalTrackCounterBrakeX = 0;
  gimbalTrackCounterBrakeY = 0;
  gimbalTrackCounterBrakeSettled = true;
}

function applyGimbalTrackCounterBrake(desired, now) {
  const rawMagnitude = Math.hypot(desired.x, desired.y);
  if (rawMagnitude >= GIMBAL_TRACK_COUNTER_BRAKE_MIN_DPS) {
    gimbalTrackLastMovingDesiredX = desired.x;
    gimbalTrackLastMovingDesiredY = desired.y;
    gimbalTrackCounterBrakeUntil = 0;
    gimbalTrackCounterBrakeSettled = false;
    return { ...desired, counterBrake: false };
  }

  if (
    GIMBAL_TRACK_COUNTER_BRAKE_MS > 0
    && !gimbalTrackCounterBrakeSettled
    && now >= gimbalTrackCounterBrakeUntil
  ) {
    const lastMagnitude = Math.hypot(gimbalTrackLastMovingDesiredX, gimbalTrackLastMovingDesiredY);
    if (lastMagnitude >= GIMBAL_TRACK_COUNTER_BRAKE_MIN_DPS) {
      const brakeMagnitude = clamp(
        lastMagnitude * GIMBAL_TRACK_COUNTER_BRAKE_GAIN,
        GIMBAL_TRACK_COUNTER_BRAKE_MIN_DPS,
        GIMBAL_TRACK_COUNTER_BRAKE_MAX_DPS
      );
      const scale = brakeMagnitude / Math.max(lastMagnitude, 1);
      gimbalTrackCounterBrakeX = -gimbalTrackLastMovingDesiredX * scale;
      gimbalTrackCounterBrakeY = -gimbalTrackLastMovingDesiredY * scale;
      gimbalTrackCounterBrakeUntil = now + GIMBAL_TRACK_COUNTER_BRAKE_MS;
      gimbalTrackCounterBrakeSettled = true;
    }
  }

  if (now < gimbalTrackCounterBrakeUntil) {
    return {
      ...desired,
      x: gimbalTrackCounterBrakeX,
      y: gimbalTrackCounterBrakeY,
      counterBrake: true
    };
  }

  return { ...desired, counterBrake: false };
}

function startGimbalCounterBrake(source = 'manual-stop', mode = 'brake') {
  const currentMagnitude = Math.hypot(gimbalLastRateX, gimbalLastRateY);
  if (GIMBAL_TRACK_COUNTER_BRAKE_MS <= 0 || currentMagnitude < GIMBAL_TRACK_COUNTER_BRAKE_MIN_DPS) {
    return false;
  }
  const brakeMagnitude = clamp(
    currentMagnitude * GIMBAL_TRACK_COUNTER_BRAKE_GAIN,
    GIMBAL_TRACK_COUNTER_BRAKE_MIN_DPS,
    GIMBAL_TRACK_COUNTER_BRAKE_MAX_DPS
  );
  const scale = brakeMagnitude / Math.max(currentMagnitude, 1);
  const brakeX = Math.round(-gimbalLastRateX * scale);
  const brakeY = Math.round(-gimbalLastRateY * scale);
  const frame = buildGimbalFrame({ joystickCommand: 0x70, joystickX: brakeX, joystickY: brakeY });
  setGimbalFrame(frame, `counter-brake:${source}`, mode, GIMBAL_TRACK_COUNTER_BRAKE_MS, {
    x: brakeX,
    y: brakeY,
    source,
    holdMs: GIMBAL_TRACK_COUNTER_BRAKE_MS
  });
  if (gimbalState.trackingActive && mode === 'track') {
    gimbalTrackCommandPauseUntil = Date.now() + GIMBAL_TRACK_COUNTER_BRAKE_MS;
  }
  return true;
}

function startGimbalLoop() {
  if (gimbalCommandTimer) return;
  gimbalLastFrame = buildGimbalFrame();
  gimbalCommandTimer = setInterval(() => {
    const now = Date.now();
    const calibrationActive = isBeaconCalibrationActive();
    if (calibrationActive) {
      // Nine-point calibration owns the gimbal output until it finishes or is cancelled.
      // Keep replaying its absolute-angle frame and suppress any follow state reasserted
      // by another client without cancelling the calibration session itself.
      if (gimbalState.trackingActive) {
        stopGimbalTracking(false, { cancelCalibration: false });
        addLog('GIMBAL', 'Blocked tracking while UWB beacon calibration owns gimbal control');
      }
      gimbalHoldUntil = 0;
      gimbalStopFramesRemaining = 0;
      gimbalTxEnabled = true;
      gimbalState.mode = 'calibration';
    } else if (gimbalState.trackingActive && now < gimbalTrackCommandPauseUntil) {
      gimbalTrackDesiredRateX = 0;
      gimbalTrackDesiredRateY = 0;
      gimbalTrackRateAccelX = 0;
      gimbalTrackRateAccelY = 0;
      gimbalLastRateX = 0;
      gimbalLastRateY = 0;
      gimbalTxEnabled = true;
      gimbalStopFramesRemaining = 0;
    } else if (gimbalState.trackingActive) {
      gimbalHoldUntil = 0;
      const rawDesired = computeActiveGimbalDesiredRate(now);
      if (rawDesired.absoluteAngle) {
        gimbalTrackDesiredRateX = rawDesired.x;
        gimbalTrackDesiredRateY = rawDesired.y;
        gimbalLastRateX = rawDesired.x;
        gimbalLastRateY = rawDesired.y;
        gimbalTrackRateAccelX = 0;
        gimbalTrackRateAccelY = 0;
        gimbalLastFrame = buildGimbalFrame({
          command: 0x72,
          param1: Math.round(rawDesired.commandYawDeg * 100),
          param2: Math.round(rawDesired.commandPitchDeg * 100)
        });
      } else {
        const desired = applyGimbalTrackCounterBrake(rawDesired, now);
        gimbalTrackDesiredRateX = desired.x;
        gimbalTrackDesiredRateY = desired.y;
        const dt = GIMBAL_COMMAND_INTERVAL_MS / 1000;
        const nextX = advanceGimbalTrackAxis(gimbalLastRateX, gimbalTrackRateAccelX, gimbalTrackDesiredRateX, dt);
        const nextY = advanceGimbalTrackAxis(gimbalLastRateY, gimbalTrackRateAccelY, gimbalTrackDesiredRateY, dt);
        gimbalLastRateX = nextX.rate;
        gimbalLastRateY = nextY.rate;
        gimbalTrackRateAccelX = nextX.accel;
        gimbalTrackRateAccelY = nextY.accel;
        gimbalLastFrame = buildGimbalFrame({
          joystickCommand: 0x70,
          joystickX: Math.round(gimbalLastRateX),
          joystickY: Math.round(gimbalLastRateY)
        });
      }
      // Dry-run computes and exposes the proposed rates without writing UART commands.
      gimbalTxEnabled = !(gimbalState.trackMode === 'beacon' && GIMBAL_BEACON_DRY_RUN);
      gimbalStopFramesRemaining = 0;
    } else if (gimbalHoldUntil && now > gimbalHoldUntil) {
      gimbalHoldUntil = 0;
      gimbalLastFrame = buildGimbalFrame({ joystickCommand: 0x70, joystickX: 0, joystickY: 0 });
      gimbalLastRateX = 0;
      gimbalLastRateY = 0;
      gimbalState.mode = gimbalState.trackingActive ? 'track' : 'idle';
      gimbalState.lastCommand = gimbalState.trackingActive ? 'track' : 'idle';
      if (!gimbalState.trackingActive) {
        gimbalTxEnabled = true;
        gimbalLastRateX = 0;
        gimbalLastRateY = 0;
        gimbalStopFramesRemaining = 4;
      }
      emitGimbalState();
    }
    if (writeGimbalFrame(gimbalLastFrame) && gimbalStopFramesRemaining > 0) {
      gimbalStopFramesRemaining -= 1;
      if (gimbalStopFramesRemaining === 0 && !gimbalState.trackingActive && !gimbalHoldUntil) {
        gimbalTxEnabled = false;
        gimbalLastFrame = buildGimbalFrame();
      }
    }
  }, GIMBAL_COMMAND_INTERVAL_MS);
}

function setGimbalFrame(frame, label, mode, holdMs = 0, target = null) {
  startGimbalLoop();
  gimbalLastFrame = frame;
    gimbalTxEnabled = true;
  gimbalStopFramesRemaining = 0;
  gimbalHoldUntil = holdMs > 0 ? Date.now() + holdMs : 0;
  gimbalState.lastCommand = label;
  gimbalState.mode = mode;
  gimbalState.lastTarget = target;
  emitGimbalState();
  writeGimbalFrame(frame);
}

function setFaceTrackerActive(active) {
  if (!gimbalTrackProcess || gimbalTrackProcess.exitCode !== null || gimbalTrackProcess.killed) return false;
  if (!gimbalTrackProcess.stdin || gimbalTrackProcess.stdin.destroyed || !gimbalTrackProcess.stdin.writable) return false;
  try {
    if (active) experimentTrackGeneration++;
    gimbalTrackProcess.stdin.write(`${JSON.stringify({ active: Boolean(active), mode_generation: experimentTrackGeneration })}\n`);
    if (experimentTrackWorker) experimentLive?.visionWorker(active ? 'start' : 'stopped', {
      ...experimentTrackWorker, mode_generation: experimentTrackGeneration
    });
    return true;
  } catch (error) {
    addLog('GIMBAL_TRACK_ERR', `Face tracker control failed: ${error.message}`);
    return false;
  }
}

function stopGimbalTracking(resetState = true, options = {}) {
  followFusionOwnsTracker = false;
  if (options.cancelCalibration !== false) cancelBeaconCalibrationSession();
  gimbalTrackStopRequested = true;
  if (experimentTrackWorker) experimentLive?.visionWorker('stopped', {
    ...experimentTrackWorker, mode_generation: experimentTrackGeneration
  });
  const shouldCounterBrake = resetState && Math.hypot(gimbalLastRateX, gimbalLastRateY) >= GIMBAL_TRACK_COUNTER_BRAKE_MIN_DPS;
  const keepWarm = GIMBAL_FACE_KEEP_WARM
    && gimbalState.trackMode === 'face'
    && isGimbalTrackingActive()
    && setFaceTrackerActive(false);
  if (gimbalTrackRestartTimer) {
    clearTimeout(gimbalTrackRestartTimer);
    gimbalTrackRestartTimer = null;
  }
  if (!keepWarm && gimbalTrackProcess && gimbalTrackProcess.exitCode === null && !gimbalTrackProcess.killed) {
    try { gimbalTrackProcess.kill('SIGTERM'); } catch (_) {}
  }
  gimbalState.trackingActive = false;
  gimbalState.trackWorkerActive = keepWarm;
  gimbalState.trackStatus = { locked: false, status: 'idle', message: 'idle', detections: 0, updatedAt: Date.now() };
  gimbalState.lastTarget = null;
  gimbalTrackTarget = null;
  gimbalTrackHolding = true;
  gimbalTrackLastTargetAt = 0;
  gimbalTrackCommandPauseUntil = 0;
  if (resetState) {
    const braked = shouldCounterBrake && startGimbalCounterBrake('track-stop', 'brake');
    resetGimbalTrackMotionState();
    if (!braked) {
      gimbalTxEnabled = true;
      gimbalState.mode = 'idle';
      gimbalLastFrame = buildGimbalFrame({ joystickCommand: 0x70, joystickX: 0, joystickY: 0 });
      gimbalStopFramesRemaining = 5;
    }
    gimbalLastRateX = 0;
    gimbalLastRateY = 0;
    emitGimbalState();
  }
  if (!keepWarm) cleanupStaleGimbalTrackWorkers('stop');
  return { ok: true, warm: keepWarm };
}

function updateGimbalTrackStatus(update = {}) {
  const next = {
    locked: false,
    status: 'lost',
    mode: gimbalState.trackMode,
    message: gimbalTrackLostMessage(),
    detections: 0,
    workerActive: isGimbalTrackingActive(),
    updatedAt: Date.now(),
    ...update
  };
  gimbalState.trackWorkerActive = isGimbalTrackingActive();
  gimbalState.trackStatus = next;
  if (!next.locked) {
    swimmerVisionSample = null;
    gimbalState.lastTarget = next;
  }
  io.emit('gimbal_track_status', next);
  emitGimbalState();
  return next;
}

function holdGimbalTrackIdle(source = 'swimmer-lost') {
  gimbalTrackDesiredRateX = 0;
  gimbalTrackDesiredRateY = 0;
  gimbalTrackRateAccelX = 0;
  gimbalTrackRateAccelY = 0;
  gimbalTrackTarget = null;
  gimbalTrackHolding = true;
  gimbalTrackLastTargetAt = 0;
  gimbalTrackLastDirection = '';
  gimbalTrackDirectionCount = 0;
  if (startGimbalCounterBrake(source, 'track')) {
    return gimbalLastFrame;
  }
  const frame = buildGimbalFrame({ joystickCommand: 0x70, joystickX: 0, joystickY: 0 });
  setGimbalFrame(frame, source, 'track', 0, { locked: false, status: 'lost', mode: gimbalState.trackMode, message: gimbalTrackLostMessage() });
  return frame;
}

function sendGimbalCancelTrack(source = 'web') {
  if (IS_SIYI) return { supported: true, hostTracking: true };
  const frame = buildGimbalFrame({ command: 0x3b, param1: 0, param2: 0 });
  setGimbalFrame(frame, `cancel-track:${source}`, 'idle', 180, { command: 0x3b });
  writeGimbalFrameBurst(frame, 5);
  addLog('GIMBAL', `Cancel track command sent (${source})`);
  return { command: 0x3b, holdMs: 180 };
}

function sendGimbalHome(source = 'web', options = {}) {
  const preserveTracking = Boolean(options.preserveTracking && gimbalState.trackingActive);
  if (!preserveTracking) {
    stopGimbalTracking(false);
    sendGimbalDetectorPaused(true, `${source}:prehome`);
    sendGimbalCancelTrack(`${source}:prehome`);
  } else {
    gimbalTrackCommandPauseUntil = Date.now() + 900;
    gimbalTrackTarget = null;
    gimbalTrackHolding = true;
    gimbalTrackLastTargetAt = 0;
    resetGimbalTrackMotionState();
    gimbalLastRateX = 0;
    gimbalLastRateY = 0;
    gimbalState.lastTarget = null;
  }
  gimbalHoldUntil = 0;
  gimbalStopFramesRemaining = 0;
  if (!preserveTracking) {
    gimbalLastRateX = 0;
    gimbalLastRateY = 0;
  }
  const disableFrame = buildGimbalFrame({ joystickCommand: 0x00, joystickX: 0, joystickY: 0 });
  writeGimbalFrameBurst(disableFrame, 5);
  const frame = buildGimbalFrame({ command: 0x71 });
  setGimbalFrame(frame, `home:${source}`, preserveTracking ? 'track' : 'home', 900, null);
  writeGimbalFrameBurst(frame, 3);
  setBeaconAbsoluteCommand(0, 0);
  beginGimbalResponseCheck(`home:${source}`);
  updateGimbalDiagnostics();
  addLog('GIMBAL', `Home command sent (${source}) preserveTracking=${preserveTracking}`);
}

function stopGimbalSerial(source = 'web') {
  stopGimbalTracking(false);
  sendGimbalDetectorPaused(true, `${source}:prestop`);
  sendGimbalCancelTrack(`${source}:prestop`);
  gimbalPendingHomeSource = '';
  gimbalTxEnabled = true;
  gimbalHoldUntil = 0;
  gimbalLastFrame = buildGimbalFrame({ joystickCommand: 0x00, joystickX: 0, joystickY: 0 });
  gimbalLastRateX = 0;
  gimbalLastRateY = 0;
  resetGimbalTrackMotionState();
  gimbalTrackCommandPauseUntil = 0;
  gimbalStopFramesRemaining = 5;
  gimbalState.mode = 'idle';
  gimbalState.lastCommand = `stop:${source}`;
  gimbalState.lastTarget = null;
  if (gimbalStream) {
    const stopFrame = buildGimbalFrame({ joystickCommand: 0x00, joystickX: 0, joystickY: 0 });
    writeGimbalFrameBurst(stopFrame, 5);
    beginGimbalResponseCheck(`stop:${source}`);
  }
  updateGimbalDiagnostics();
  emitGimbalState();
  addLog('GIMBAL', `Serial stopped (${source})`);
}

function normalizeGimbalDelta(dx, dy) {
  return {
    x: clamp(Math.round(asFiniteNumber(dx, 0) * GIMBAL_YAW_SIGN), -GIMBAL_MAX_PIXEL_X, GIMBAL_MAX_PIXEL_X),
    y: clamp(Math.round(asFiniteNumber(dy, 0) * GIMBAL_PITCH_SIGN), -GIMBAL_MAX_PIXEL_Y, GIMBAL_MAX_PIXEL_Y)
  };
}

function sendGimbalClickTarget(dx, dy, holdMs = null) {
  beginGimbalResponseCheck('click');
  const delta = normalizeGimbalDelta(dx, dy);
  if (GIMBAL_CLICK_CONTROL_MODE === 'rate') {
    const plan = planGimbalClickMove(delta.x, delta.y);
    const clickHoldMs = holdMs === null ? plan.holdMs : Math.min(holdMs, plan.holdMs);
    const frame = buildGimbalFrame({ joystickCommand: 0x70, joystickX: plan.rateX, joystickY: plan.rateY });
    setGimbalFrame(frame, 'click-relative', 'click', clickHoldMs, { ...delta, ...plan, controlMode: 'rate', holdMs: clickHoldMs });
    addLog('GIMBAL', `Click relative dx=${delta.x} dy=${delta.y} yaw=${plan.yawDeg.toFixed(1)} pitch=${plan.pitchDeg.toFixed(1)} rateX=${plan.rateX} rateY=${plan.rateY} holdMs=${clickHoldMs}`);
    return { ...delta, ...plan, controlMode: 'rate', holdMs: clickHoldMs };
  }

  if (GIMBAL_CLICK_CONTROL_MODE === 'select_target') {
    const clickHoldMs = holdMs === null ? GIMBAL_CLICK_TARGET_HOLD_MS : Math.max(40, Number(holdMs || GIMBAL_CLICK_TARGET_HOLD_MS));
    const frame = buildGimbalFrame({ joystickCommand: 0x60, joystickX: delta.x, joystickY: delta.y });
    setGimbalFrame(frame, 'select-target', 'click', clickHoldMs, { ...delta, controlMode: 'select_target', holdMs: clickHoldMs });
    writeGimbalFrameBurst(frame, 3);
    addLog('GIMBAL', `Select target via joystick field dx=${delta.x} dy=${delta.y} holdMs=${clickHoldMs}`);
    return { ...delta, controlMode: 'select_target', holdMs: clickHoldMs };
  }

  if (GIMBAL_CLICK_CONTROL_MODE === 'point_track') {
    const clickHoldMs = holdMs === null ? GIMBAL_CLICK_TARGET_HOLD_MS : Math.max(40, Number(holdMs || GIMBAL_CLICK_TARGET_HOLD_MS));
    const frame = buildGimbalFrame({ command: 0x3a, param1: delta.x, param2: delta.y });
    setGimbalFrame(frame, 'point-track', 'click', clickHoldMs, { ...delta, controlMode: 'point_track', command: 0x3a, holdMs: clickHoldMs });
    writeGimbalFrameBurst(frame, 5);
    addLog('GIMBAL', `Point track command 3AH dx=${delta.x} dy=${delta.y} holdMs=${clickHoldMs}`);
    return { ...delta, controlMode: 'point_track', command: 0x3a, holdMs: clickHoldMs };
  }

  const ray = gimbalAnglesFromPixelDelta(delta.x, delta.y);
  const feedback = gimbalState.feedback;
  const feedbackFresh = feedback && feedback.checksumValid && Date.now() - feedback.updatedAt <= 500;
  const currentYawDeg = feedbackFresh ? asFiniteNumber(feedback.yawDeg, 0) : 0;
  const currentPitchDeg = feedbackFresh ? asFiniteNumber(feedback.pitchDeg, 0) : 0;
  const targetYawDeg = clamp(currentYawDeg + ray.yawDeg, GIMBAL_YAW_MIN_DEG, GIMBAL_YAW_MAX_DEG);
  const targetPitchDeg = clamp(currentPitchDeg + ray.pitchDeg, GIMBAL_PITCH_MIN_DEG, GIMBAL_PITCH_MAX_DEG);
  const angleYaw = Math.round(targetYawDeg * 100);
  const anglePitch = Math.round(targetPitchDeg * 100);
  const maxAngle = Math.max(Math.abs(ray.yawDeg), Math.abs(ray.pitchDeg));
  const clickHoldMs = holdMs === null
    ? clamp(Math.round(maxAngle * 55 + 480), 480, 2200)
    : Math.max(120, Number(holdMs || 900));
  const frame = buildGimbalFrame({ command: 0x72, param1: angleYaw, param2: anglePitch });
  const target = {
    ...delta,
    controlMode: 'guided_angle',
    command: 0x72,
    offsetYawDeg: ray.yawDeg,
    offsetPitchDeg: ray.pitchDeg,
    currentYawDeg,
    currentPitchDeg,
    targetYawDeg,
    targetPitchDeg,
    angleYaw,
    anglePitch,
    feedbackFresh: Boolean(feedbackFresh),
    limited: targetYawDeg !== currentYawDeg + ray.yawDeg || targetPitchDeg !== currentPitchDeg + ray.pitchDeg,
    holdMs: clickHoldMs
  };
  setGimbalFrame(frame, 'guided-angle', 'click', clickHoldMs, target);
  writeGimbalFrameBurst(frame, 5);
  addLog('GIMBAL', `Guided angle 72H dx=${delta.x} dy=${delta.y} current=${currentYawDeg.toFixed(2)},${currentPitchDeg.toFixed(2)} target=${targetYawDeg.toFixed(2)},${targetPitchDeg.toFixed(2)} holdMs=${clickHoldMs}`);
  return target;
}

function publicBeaconCalibrationState() {
  const now = Date.now();
  const uwbReady = Boolean(calibrationUwbObservation(systemState.telemetry.uwb, now));
  const feedback = gimbalState.feedback;
  const feedbackReady = !IS_SIYI || Boolean(feedback?.checksumValid === true && feedback.attitudeValid !== false
    && now >= Number(feedback.updatedAt) && now - Number(feedback.updatedAt) <= 300);
  const available = Boolean(gimbalState.portOpen && uwbReady && feedbackReady);
  return {
    ...gimbalBeaconCalibrationState,
    available,
    unavailableReason: !gimbalState.portOpen ? '云台连接未打开' : !feedbackReady ? '等待实时云台姿态反馈'
      : systemState.telemetry.uwb.elevationValid === false ? 'UWB 仰角未通过等高验证，暂不能进行三维校准'
      : !uwbReady ? '等待有效 UWB 定位，请将信标放在基站视野内并保持静止' : '',
    defaultProfile: 'precision25',
    profiles: [{id:'precision25', label:'25 点精细校准', total:25}, {id:'quick9', label:'9 点快速校准', total:9}],
    samples: gimbalBeaconCalibrationState.samples.map((sample) => ({ ...sample }))
  };
}

function isBeaconCalibrationActive() {
  return Boolean(gimbalBeaconCalibrationState && gimbalBeaconCalibrationState.active);
}

function beaconCalibrationTrackingConflict() {
  return {
    ok: false,
    statusCode: 409,
    error: 'UWB beacon calibration owns gimbal control; finish or cancel calibration before starting tracking'
  };
}

function moveGimbalToCalibrationPoint(point) {
  const yawDeg = Number(point.yawDeg);
  const pitchDeg = Number(point.pitchDeg);
  if (!Number.isFinite(yawDeg) || !Number.isFinite(pitchDeg) || yawDeg < GIMBAL_YAW_MIN_DEG || yawDeg > GIMBAL_YAW_MAX_DEG
    || pitchDeg < GIMBAL_PITCH_MIN_DEG || pitchDeg > GIMBAL_PITCH_MAX_DEG) throw new Error('Calibration point exceeds gimbal limits');
  const frame = buildGimbalFrame({ command: 0x72, param1: Math.round(yawDeg * 100), param2: Math.round(pitchDeg * 100) });
  const target = { controlMode: 'beacon_calibration', command: 0x72, targetYawDeg: yawDeg, targetPitchDeg: pitchDeg };
  setGimbalFrame(frame, 'beacon-calibration', 'calibration', 1200, target);
  writeGimbalFrameBurst(frame, 5);
  setBeaconAbsoluteCommand(yawDeg, pitchDeg);
  gimbalBeaconCalibrationState.point = { yawDeg, pitchDeg, role: point.role || 'fit' };
  gimbalBeaconCalibrationState.status = 'awaiting_center';
  gimbalBeaconCalibrationState.readyAt = Date.now() + 1200;
  gimbalBeaconCalibrationState.message = 'Move the UWB beacon to the image center, then capture this point.';
  return target;
}

function persistBeaconCalibration(result) {
  const previous = { ...GIMBAL_BEACON_CONFIG };
  if (!result || result.model !== 'rigid_3d' || !result.extrinsic_3d) throw new Error('Unsupported UWB beacon calibration model');
  Object.assign(GIMBAL_BEACON_CONFIG, { extrinsic_3d: result.extrinsic_3d, calibration_required: false });
  const errors = validateSystemConfig(config);
  if (errors.length) {
    Object.keys(GIMBAL_BEACON_CONFIG).forEach((key) => delete GIMBAL_BEACON_CONFIG[key]);
    Object.assign(GIMBAL_BEACON_CONFIG, previous);
    throw new Error(`Calibrated config is invalid: ${errors.join('; ')}`);
  }
  const tempFile = `${SYSTEM_CONFIG_FILE}.calibration.tmp`;
  try {
    fs.writeFileSync(tempFile, `${JSON.stringify(config, null, 2)}\n`, 'utf8');
    fs.renameSync(tempFile, SYSTEM_CONFIG_FILE);
  } catch (error) {
    try { if (fs.existsSync(tempFile)) fs.unlinkSync(tempFile); } catch (_cleanupError) {}
    Object.keys(GIMBAL_BEACON_CONFIG).forEach((key) => delete GIMBAL_BEACON_CONFIG[key]);
    Object.assign(GIMBAL_BEACON_CONFIG, previous);
    throw error;
  }
  Object.assign(gimbalState.beacon, { calibrationRequired: false, calibrationModel: 'rigid_3d', extrinsic3dEnabled: true, calibrationMetrics: result.metrics });
}

function startBeaconCalibrationSession(options = {}) {
  if (isBeaconCalibrationActive()) throw new Error('UWB beacon calibration is already active');
  if (!gimbalState.portOpen) throw new Error('Gimbal control port is not open');
  const resumeBeaconTracking = Boolean(gimbalState.trackingActive && gimbalState.trackMode === 'beacon');
  const profile = options.profile || 'precision25';
  const points = generateBeaconCalibrationPoints(Math.random, { profile,
    limits: {yawMinDeg:GIMBAL_YAW_MIN_DEG, yawMaxDeg:GIMBAL_YAW_MAX_DEG, pitchMinDeg:GIMBAL_PITCH_MIN_DEG, pitchMaxDeg:GIMBAL_PITCH_MAX_DEG} });
  assertBeaconCalibrationGrid(points, { yawMinDeg: GIMBAL_YAW_MIN_DEG, yawMaxDeg: GIMBAL_YAW_MAX_DEG,
    pitchMinDeg: GIMBAL_PITCH_MIN_DEG, pitchMaxDeg: GIMBAL_PITCH_MAX_DEG });
  const readiness = publicBeaconCalibrationState();
  if (!readiness.available) throw new Error(readiness.unavailableReason);
  if (systemState.telemetry.armed || uwbFollowState.active || uwbFollowState.followRequested) throw new Error('Stop vessel following and disarm before starting gimbal calibration');
  gimbalBeaconCalibrationState = {
    active: true,
    status: 'moving',
    index: 0,
    total: points.length,
    profile,
    receiverIdentity: null,
    points,
    point: null,
    samples: [],
    result: null,
    resumeBeaconTracking,
    message: 'Moving to calibration point 1.'
  };
  stopGimbalTracking(false, { cancelCalibration: false });
  resetGimbalTrackMotionState();
  gimbalTrackDesiredRateX = 0;
  gimbalTrackDesiredRateY = 0;
  gimbalLastRateX = 0;
  gimbalLastRateY = 0;
  moveGimbalToCalibrationPoint(points[0]);
  addLog('GIMBAL', `${points.length}-point UWB calibration started; beacon tracking paused=${resumeBeaconTracking}`);
  return publicBeaconCalibrationState();
}

function circularMeanDeg(values) {
  const radians = values.map((value) => Number(value) * Math.PI / 180);
  const sin = radians.reduce((sum, value) => sum + Math.sin(value), 0);
  const cos = radians.reduce((sum, value) => sum + Math.cos(value), 0);
  return Math.atan2(sin, cos) * 180 / Math.PI;
}

function mean(values) {
  return values.reduce((sum, value) => sum + Number(value), 0) / values.length;
}

function cancelBeaconCalibrationSession() {
  if (!gimbalBeaconCalibrationState.active) return;
  gimbalBeaconCalibrationState.active = false;
  gimbalBeaconCalibrationState.status = 'cancelled';
  gimbalBeaconCalibrationState.resumeBeaconTracking = false;
  gimbalBeaconCalibrationState.message = 'Calibration cancelled by a newer gimbal command.';
}

function assertBeaconCalibrationSession(session) {
  if (session !== gimbalBeaconCalibrationState || !session.active) throw new Error('Calibration cancelled');
  if (!gimbalState.portOpen) throw new Error('Gimbal control port closed during calibration');
}

async function collectBeaconCalibrationReading() {
  let readings = [];
  const clocks = new Set();
  const session = gimbalBeaconCalibrationState;
  const point = { ...session.point };
  if (!Number.isFinite(point.yawDeg) || !Number.isFinite(point.pitchDeg)) throw new Error('Calibration target angle is unavailable');
  const deadline = performance.now() + 5000;
  let identity = session.receiverIdentity || null, lastAt = null;
  let lastError = 'Not enough distinct stable UWB observations; hold the beacon still and retry this point';
  while (performance.now() < deadline) {
    assertBeaconCalibrationSession(session);
    const now = Date.now();
    const sample = calibrationUwbObservation(systemState.telemetry.uwb, now, identity);
    if (sample && lastAt !== null && sample.at < lastAt) throw new Error('UWB source clock changed during calibration');
    if (sample && !clocks.has(sample.at)) {
      try {
        const pose = calibrationGimbalPose(gimbalState.feedback, point, now, IS_SIYI);
        if (IS_SIYI && Math.abs(sample.at - Number(gimbalState.feedback.updatedAt)) > 150) throw new Error('Waiting for time-aligned UWB and gimbal feedback');
        if (lastAt !== null && sample.at - lastAt > 300) readings = [];
        readings.push({ ...sample, ...pose });
        clocks.add(sample.at); lastAt = sample.at; identity = sample.key;
        if (readings.length > 40) readings.shift();
        if (readings.length >= 32) {
          const averaged = summarizeBeaconCalibrationReadings(readings);
          assertBeaconCalibrationSession(session);
          return averaged;
        }
      } catch (error) {
        lastError = error.message;
      }
    } else if (!sample) {
      lastError = 'Waiting for valid UWB observations; keep the beacon still at image center';
    }
    await new Promise(resolve => setTimeout(resolve, 40));
  }
  assertBeaconCalibrationSession(session);
  throw new Error(lastError);
}

async function captureBeaconCalibrationPoint() {
  const session = gimbalBeaconCalibrationState;
  assertBeaconCalibrationSession(session);
  if (session.captureInProgress) throw new Error('Calibration capture already in progress');
  if (Date.now() < Number(session.readyAt || 0)) throw new Error('Wait for the gimbal to settle');
  session.captureInProgress = true;
  try {
    const averaged = await collectBeaconCalibrationReading();
    assertBeaconCalibrationSession(session);
    session.captureError = '';
    session.receiverIdentity = averaged.receiverIdentity;
    session.samples.push({ point: session.index + 1, role: session.points[session.index].role || 'fit', ...averaged, capturedAt: Date.now() });
    session.index += 1;
    if (session.index < session.total) {
      session.status = 'moving';
      session.message = `Moving to calibration point ${session.index + 1}.`;
      moveGimbalToCalibrationPoint(session.points[session.index]);
      return publicBeaconCalibrationState();
    }
    const result = fitBeaconCalibration(session.samples);
    assertBeaconCalibrationSession(session);
    persistBeaconCalibration(result);
    const resumeBeaconTracking = session.resumeBeaconTracking === true;
    session.active = false;
    session.status = 'complete';
    session.result = result;
    session.resumeBeaconTracking = false;
    session.message = resumeBeaconTracking
      ? 'Multi-point 3D UWB beacon calibration completed; Beacon tracking resumed.'
      : 'Multi-point 3D UWB beacon calibration completed.';
    if (resumeBeaconTracking) {
      const resumed = startGimbalBeaconTracking();
      if (!resumed.ok) {
        session.message += ` Tracking resume failed: ${resumed.error}`;
        addLog('GIMBAL_ERR', session.message);
      }
    } else {
      stopGimbalTracking(true);
    }
    return publicBeaconCalibrationState();
  } finally {
    session.captureInProgress = false;
  }
}

function planGimbalClickMove(dx, dy) {
  const { yawDeg, pitchDeg } = gimbalAnglesFromPixelDelta(dx, dy);
  const maxAngle = Math.max(Math.abs(yawDeg), Math.abs(pitchDeg));
  if (maxAngle < 0.01) {
    return { rateX: 0, rateY: 0, holdMs: GIMBAL_CLICK_HOLD_MIN_MS, yawDeg, pitchDeg };
  }
  const baseRate = Math.min(GIMBAL_CLICK_RATE_DPS, GIMBAL_MAX_RATE_DPS);
  const rateX = clamp(Math.round((yawDeg / maxAngle) * baseRate), -GIMBAL_MAX_RATE_DPS, GIMBAL_MAX_RATE_DPS);
  const rateY = clamp(Math.round((pitchDeg / maxAngle) * baseRate), -GIMBAL_MAX_RATE_DPS, GIMBAL_MAX_RATE_DPS);
  const holdMs = clamp(
    Math.round((maxAngle / Math.max(baseRate, 1)) * 1000 * GIMBAL_CLICK_DURATION_SCALE + GIMBAL_CLICK_EXTRA_MS),
    GIMBAL_CLICK_HOLD_MIN_MS,
    GIMBAL_CLICK_HOLD_MAX_MS
  );
  return { rateX, rateY, holdMs, yawDeg, pitchDeg };
}

function undistortNormalizedPoint(xd, yd) {
  const [k1 = 0, k2 = 0, p1 = 0, p2 = 0, k3 = 0] = GIMBAL_CALIB_DIST;
  if (!k1 && !k2 && !p1 && !p2 && !k3) {
    return { x: xd, y: yd };
  }
  let x = xd;
  let y = yd;
  for (let index = 0; index < 6; index += 1) {
    const r2 = x * x + y * y;
    const radial = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2;
    const tx = 2 * p1 * x * y + p2 * (r2 + 2 * x * x);
    const ty = p1 * (r2 + 2 * y * y) + 2 * p2 * x * y;
    x = (xd - tx) / Math.max(radial, 1e-6);
    y = (yd - ty) / Math.max(radial, 1e-6);
  }
  return { x, y };
}

function gimbalAnglesFromPixelDelta(dx, dy) {
  const u = GIMBAL_CALIB_WIDTH * .5 + asFiniteNumber(dx, 0);
  const v = GIMBAL_CALIB_HEIGHT * .5 + asFiniteNumber(dy, 0);
  const xd = (u - GIMBAL_CALIB_CX) / Math.max(GIMBAL_CALIB_FX, 1e-6);
  const yd = (v - GIMBAL_CALIB_CY) / Math.max(GIMBAL_CALIB_FY, 1e-6);
  const ray = undistortNormalizedPoint(xd, yd);
  const yawDeg = Math.atan2(ray.x, 1) * 180 / Math.PI;
  const pitchDeg = Math.atan2(ray.y, Math.sqrt(ray.x * ray.x + 1)) * 180 / Math.PI;
  return { yawDeg, pitchDeg, rayX: ray.x, rayY: ray.y, fx: GIMBAL_CALIB_FX, fy: GIMBAL_CALIB_FY };
}

function sendGimbalZoomReset(source = 'web') {
  beginGimbalResponseCheck(`zoom-reset:${source}`);
  const command = 0x45;
  const param1 = 0x0100; // Byte4=0, Byte5=1: restore all visible-light zoom to 1.0x.
  const param2 = 0;
  const burstFrames = clamp(Math.round(asFiniteNumber(gimbalFocusConfig.burst_frames, 8)), 1, 30);
  const holdMs = clamp(Math.round(asFiniteNumber(gimbalFocusConfig.hold_ms, 650)), 80, 3000);
  const disableFrame = buildGimbalFrame({ joystickCommand: 0x00, joystickX: 0, joystickY: 0 });
  writeGimbalFrameBurst(disableFrame, 3);
  const frame = buildGimbalFrame({ command, param1, param2 });
  setGimbalFrame(frame, `zoom-reset:${source}`, 'camera', holdMs, { command, param1, param2 });
  writeGimbalFrameBurst(frame, burstFrames);
  addLog('GIMBAL', `Visible zoom reset sent command=0x${command.toString(16)} param1=0x${param1.toString(16)}`);
  return { command, param1, param2, burstFrames, holdMs };
}

function sendGimbalOsd(mode = 0, source = 'web') {
  if (IS_SIYI) return { supported: false, message: 'SIYI A8 RTSP OSD is not controlled by the ZTD protocol' };
  beginGimbalResponseCheck(`osd:${source}`);
  const osdMode = clamp(Math.round(asFiniteNumber(mode, 0)), 0, 2);
  const frame = buildGimbalFrame({ command: 0x37, param1: osdMode, param2: 0 });
  setGimbalFrame(frame, `osd:${osdMode}:${source}`, 'osd', 240, { command: 0x37, osdMode });
  writeGimbalFrameBurst(frame, 5);
  addLog('GIMBAL', `OSD mode sent mode=${osdMode} (0=hide, 1=track-only, 2=all)`);
  return { command: 0x37, osdMode, holdMs: 240 };
}

function sendGimbalRecordCommand(action = 'start', source = 'web') {
  // SIYI SD recording is a toggle. Replaying the legacy burst would undo it.
  // Keep recording on RK3588, without changing the camera SD card state.
  if (IS_SIYI) return { supported: false, recordingTarget: 'rk3588', action };
  beginGimbalResponseCheck(`record-${action}:${source}`);
  const mode = action === 'stop' || Number(action) === 2 ? 2 : 1;
  const frame = buildGimbalFrame({ command: 0x33, param1: mode, param2: 0 });
  setGimbalFrame(frame, `record:${mode}:${source}`, 'record', 240, { command: 0x33, recordMode: mode });
  writeGimbalFrameBurst(frame, 5);
  addLog('GIMBAL', `Record command sent mode=${mode} (1=start, 2=stop)`);
  return { command: 0x33, recordMode: mode, holdMs: 240 };
}

function sendGimbalStreamProfile(streamIndex = GIMBAL_RECORD_STREAM_INDEX, quality = GIMBAL_RECORD_STREAM_QUALITY, source = 'web') {
  if (IS_SIYI) return { supported: false, message: 'SIYI encoding is configured using SDK 0x21' };
  const stream = clamp(Math.round(asFiniteNumber(streamIndex, GIMBAL_RECORD_STREAM_INDEX)), 0, 3);
  const compression = clamp(Math.round(asFiniteNumber(quality, GIMBAL_RECORD_STREAM_QUALITY)), 0, 5);
  const param1 = (stream << 8) | compression;
  const frame = buildGimbalFrame({ command: 0x2f, param1, param2: 0 });
  setGimbalFrame(frame, `stream-profile:${stream}:${compression}:${source}`, 'camera', 260, {
    command: 0x2f,
    compression,
    streamIndex: stream,
    streamName: stream === 1 ? 'live/0' : (stream === 2 ? 'live/1' : (stream === 3 ? 'live/2' : 'default'))
  });
  writeGimbalFrameBurst(frame, 5);
  addLog('GIMBAL', `Stream profile sent command=0x2f compression=${compression} stream=${stream}`);
  return { command: 0x2f, compression, streamIndex: stream, param1, holdMs: 260 };
}

function sendGimbalLaserRange(mode = 'single', source = 'web') {
  const normalized = String(mode || 'single').trim().toLowerCase();
  const command = normalized === 'continuous' || normalized === 'start'
    ? 0x3e
    : (normalized === 'stop' || normalized === 'end' ? 0x3f : 0x3d);
  const label = command === 0x3e ? 'laser-range-continuous' : (command === 0x3f ? 'laser-range-stop' : 'laser-range-single');
  const frame = buildGimbalFrame({ command, param1: 0, param2: 0 });
  setGimbalFrame(frame, `${label}:${source}`, 'laser', 260, { command, mode: normalized });
  writeGimbalFrameBurst(frame, 5);
  addLog('GIMBAL', `Laser range command sent command=0x${command.toString(16)} mode=${normalized}`);
  return { command, mode: normalized, holdMs: 260 };
}

function sendGimbalJsonCommand(payloadText, source = 'web') {
  const { frame, payloadLength } = buildGimbalJsonFrame(payloadText);
  setGimbalFrame(frame, `json:${source}`, 'json', 240, { command: 0x90, payload: payloadText, payloadLength });
  writeGimbalFrameBurst(frame, 3);
  addLog('GIMBAL', `JSON command sent payload=${payloadText}`);
  return { command: 0x90, payload: payloadText, payloadLength, holdMs: 240 };
}

function waitForGimbalRx(previousLength, timeoutMs = 900) {
  return new Promise((resolve) => {
    const startedAt = Date.now();
    let lastLength = gimbalRxBuffer.length;
    let lastGrowthAt = 0;
    const timer = setInterval(() => {
      const now = Date.now();
      if (gimbalRxBuffer.length > lastLength) {
        lastLength = gimbalRxBuffer.length;
        lastGrowthAt = now;
      }
      const hasData = gimbalRxBuffer.length > previousLength;
      const quietEnough = hasData && lastGrowthAt && now - lastGrowthAt >= 250;
      if (quietEnough || now - startedAt >= timeoutMs) {
        clearInterval(timer);
        const rx = gimbalRxBuffer.subarray(previousLength);
        resolve({
          ascii: rx.toString('utf8').replace(/\0/g, ''),
          hex: rx.toString('hex'),
          bytes: rx.length,
          timeout: rx.length === 0
        });
      }
    }, 50);
  });
}

function sendGimbalDetectorPaused(paused, source = 'web') {
  if (IS_SIYI) return { supported: false, hostTracking: true, paused: Boolean(paused) };
  const payload = `{"pausedetecor":"${paused ? '1' : '0'}"}`;
  const result = sendGimbalJsonCommand(payload, source);
  return { ...result, paused: Boolean(paused) };
}

function slewGimbalRate(nextX, nextY) {
  const x = gimbalLastRateX + clamp(nextX - gimbalLastRateX, -GIMBAL_RATE_SLEW_DPS, GIMBAL_RATE_SLEW_DPS);
  const y = gimbalLastRateY + clamp(nextY - gimbalLastRateY, -GIMBAL_RATE_SLEW_DPS, GIMBAL_RATE_SLEW_DPS);
  gimbalLastRateX = x;
  gimbalLastRateY = y;
  return { x, y };
}

function gimbalRateFromDelta(dx, dy, gain, useSlew = true) {
  function activeError(value) {
    const abs = Math.abs(value);
    if (abs <= GIMBAL_TRACK_HOLD_ZONE_PX) return 0;
    const trimmed = abs - GIMBAL_TRACK_HOLD_ZONE_PX;
    const normalized = Math.min(1, trimmed / Math.max(1, GIMBAL_TRACK_FAST_ZONE_PX - GIMBAL_TRACK_HOLD_ZONE_PX));
    const boost = 0.65 + normalized * normalized * 0.75;
    return Math.sign(value) * trimmed * boost;
  }
  const activeDx = activeError(dx);
  const activeDy = activeError(dy);
  const angles = gimbalAnglesFromPixelDelta(activeDx, activeDy);
  const rawX = activeDx === 0 ? 0 : angles.yawDeg * GIMBAL_TRACK_ANGLE_GAIN;
  const rawY = activeDy === 0 ? 0 : angles.pitchDeg * GIMBAL_TRACK_ANGLE_GAIN;
  const rate = {
    x: clamp(Math.round(rawX), -GIMBAL_MAX_RATE_DPS, GIMBAL_MAX_RATE_DPS),
    y: clamp(Math.round(rawY), -GIMBAL_MAX_RATE_DPS, GIMBAL_MAX_RATE_DPS)
  };
  return useSlew ? slewGimbalRate(rate.x, rate.y) : rate;
}

function sendGimbalTrackDelta(dx, dy, vx = 0, vy = 0, metadata = {}) {
  const pixels = trackerControlPixels(dx, dy, vx, vy, metadata, GIMBAL_CALIB_WIDTH, GIMBAL_CALIB_HEIGHT);
  ({ dx, dy, vx, vy } = pixels);
  const delta = normalizeGimbalDelta(dx, dy);
  const now = Date.now();
  let measuredVx = asFiniteNumber(vx, 0) * GIMBAL_YAW_SIGN;
  let measuredVy = asFiniteNumber(vy, 0) * GIMBAL_PITCH_SIGN;
  if (Math.abs(measuredVx) < GIMBAL_TRACK_VELOCITY_DEADBAND_PX_S) measuredVx = 0;
  if (Math.abs(measuredVy) < GIMBAL_TRACK_VELOCITY_DEADBAND_PX_S) measuredVy = 0;
  const velocityAlpha = Boolean(metadata.coasting)
    ? Math.min(GIMBAL_TRACK_VELOCITY_ALPHA, 0.22)
    : GIMBAL_TRACK_VELOCITY_ALPHA;
  gimbalTrackFilteredVx = gimbalTrackFilteredVx * (1 - velocityAlpha) + measuredVx * velocityAlpha;
  gimbalTrackFilteredVy = gimbalTrackFilteredVy * (1 - velocityAlpha) + measuredVy * velocityAlpha;
  if (Boolean(metadata.coasting)) {
    gimbalTrackFilteredVx *= GIMBAL_TRACK_VELOCITY_DECAY;
    gimbalTrackFilteredVy *= GIMBAL_TRACK_VELOCITY_DECAY;
  }
  gimbalTrackTarget = {
    x: delta.x,
    y: delta.y,
    vx: gimbalTrackFilteredVx,
    vy: gimbalTrackFilteredVy,
    rawVx: measuredVx,
    rawVy: measuredVy,
    flowQuality: Number(metadata.flow_quality),
    coasting: Boolean(metadata.coasting),
    predictionAgeMs: Math.max(0, asFiniteNumber(metadata.prediction_age_ms, 0)),
    detectorAgeMs: Math.max(0, asFiniteNumber(metadata.detector_age_ms, 0))
  };
  gimbalTrackLastTargetAt = now;
  const desired = computeGimbalTrackDesiredRate(now);
  gimbalTrackDesiredRateX = desired.x;
  gimbalTrackDesiredRateY = desired.y;
  gimbalState.mode = 'track';
  gimbalState.lastCommand = `${gimbalState.trackMode || 'target'}-track`;
  startGimbalLoop();
  gimbalTxEnabled = true;
  return {
    ...delta,
    rateX: Math.round(gimbalLastRateX),
    rateY: Math.round(gimbalLastRateY),
    desiredRateX: Math.round(desired.x * 10) / 10,
    desiredRateY: Math.round(desired.y * 10) / 10,
    predictedX: Math.round(asFiniteNumber(desired.predictedX, delta.x)),
    predictedY: Math.round(asFiniteNumber(desired.predictedY, delta.y)),
    targetSpeed: Math.round(asFiniteNumber(desired.targetSpeed, 0)),
    rawVx: Math.round(asFiniteNumber(gimbalTrackTarget.rawVx, 0) * 10) / 10,
    rawVy: Math.round(asFiniteNumber(gimbalTrackTarget.rawVy, 0) * 10) / 10,
    filteredVx: Math.round(asFiniteNumber(gimbalTrackTarget.vx, 0) * 10) / 10,
    filteredVy: Math.round(asFiniteNumber(gimbalTrackTarget.vy, 0) * 10) / 10,
    leadMs: Math.round(asFiniteNumber(desired.leadMs, 0)),
    detectorAgeMs: Math.round(asFiniteNumber(desired.detectorAgeMs, 0)),
    angleGain: Math.round(asFiniteNumber(desired.angleGain, 0) * 100) / 100,
    limited: Boolean(desired.limited),
    smooth: true,
    gated: Boolean(desired.gated),
    axis: Math.abs(delta.x) >= Math.abs(delta.y) ? 'x' : 'y'
  };
}

function isGimbalTrackingActive() {
  return Boolean(gimbalTrackProcess && gimbalTrackProcess.exitCode === null && !gimbalTrackProcess.killed);
}

function cleanupStaleGimbalTrackWorkers(reason = 'cleanup') {
  if (SIMULATION_MODE) return;
  const scriptMarkers = [
    path.join(PROJECT_ROOT, 'scripts', 'infer_video.py'),
    path.join(PROJECT_ROOT, 'scripts', 'face_track.py')
  ];
  const protectedPid = gimbalTrackProcess && gimbalTrackProcess.pid ? Number(gimbalTrackProcess.pid) : 0;
  for (const marker of scriptMarkers) {
    const child = spawn('pgrep', ['-f', marker], { windowsHide: true });
    let output = '';
    child.stdout.on('data', (chunk) => { if (output.length < 65536) output += chunk; });
    child.on('error', () => {}); // pgrep is unavailable on Windows.
    child.on('close', () => {
      // Re-read the protected PID: tracking may have started while pgrep was running.
      const currentPid = gimbalTrackProcess?.pid || protectedPid;
      const pids = output.split(/\s+/).map(Number)
        .filter((pid) => Number.isInteger(pid) && pid > 1 && pid !== process.pid && pid !== child.pid && pid !== currentPid);
      for (const pid of pids) {
        try { process.kill(pid, 'SIGTERM'); addLog('GIMBAL_TRACK', `Killed stale tracker pid=${pid} reason=${reason}`); }
        catch (error) { addLog('GIMBAL_ERR', `Failed to kill stale tracker pid=${pid}: ${error.message}`); }
      }
    });
  }
}

function normalizeGimbalTrackMode(value) {
  const mode = String(value || '').trim().toLowerCase();
  if (mode === 'beacon' || mode === 'uwb') return 'beacon';
  return mode === 'swimmer' ? 'swimmer' : 'face';
}

function gimbalTrackLostMessage(mode = gimbalState.trackMode) {
  if (normalizeGimbalTrackMode(mode) === 'beacon') return 'UWB signal stale';
  return normalizeGimbalTrackMode(mode) === 'swimmer' ? 'can not find swimmer' : 'CAN NOT FIND FACE';
}

function startGimbalBeaconTracking() {
  if (isBeaconCalibrationActive()) return beaconCalibrationTrackingConflict();
  if (IS_SIYI && GIMBAL_BEACON_CONFIG.calibration_required === true) {
    return { ok: false, error: 'SIYI A8 replacement requires UWB-to-camera recalibration before beacon tracking' };
  }
  if (GIMBAL_BEACON_CONFIG.enabled === false) {
    return { ok: false, error: 'UWB beacon tracking is disabled in config' };
  }
  stopGimbalTracking(false);
  gimbalTrackStopRequested = false;
  gimbalState.trackMode = 'beacon';
  gimbalState.trackingActive = true;
  gimbalState.trackWorkerActive = false;
  gimbalState.mode = 'track';
  gimbalTrackTarget = null;
  gimbalTrackLastTargetAt = 0;
  gimbalTrackHolding = false;
  gimbalTrackCommandPauseUntil = 0;
  gimbalBeaconSourceGuard = null;
  const feedback = gimbalState.feedback || {};
  if (feedback.checksumValid !== false && Number(feedback.updatedAt) > 0 && Date.now() - Number(feedback.updatedAt) <= 500) {
    setBeaconAbsoluteCommand(feedback.yawDeg, feedback.pitchDeg);
  } else if (!gimbalBeaconAbsoluteCommand.initialized) {
    setBeaconAbsoluteCommand(0, 0);
  }
  resetGimbalTrackMotionState();
  const desired = computeGimbalBeaconDesiredRate(Date.now());
  gimbalState.lastCommand = GIMBAL_BEACON_DRY_RUN ? 'beacon-dry-run' : 'beacon-track';
  startGimbalLoop();
  gimbalTxEnabled = !GIMBAL_BEACON_DRY_RUN;
  updateGimbalTrackStatus({
    ...(gimbalState.lastTarget || {}),
    mode: 'beacon',
    workerActive: false,
    dryRun: GIMBAL_BEACON_DRY_RUN,
    desiredRateX: desired.x,
    desiredRateY: desired.y
  });
  addLog('GIMBAL', `UWB beacon tracking started dryRun=${GIMBAL_BEACON_DRY_RUN}`);
  return { ok: true, mode: 'beacon', detector: 'uwb', dryRun: GIMBAL_BEACON_DRY_RUN };
}

function startGimbalTracking(options = {}) {
  if (isBeaconCalibrationActive()) return beaconCalibrationTrackingConflict();
  const requestedMode = normalizeGimbalTrackMode(options.mode || options.detectorMode || options.target);
  if (requestedMode === 'beacon') return startGimbalBeaconTracking();
  const warmOnly = requestedMode === 'face' && Boolean(options.warmOnly);
  if (isGimbalTrackingActive()) {
    const reusableFaceWorker = requestedMode === 'face' && gimbalState.trackMode === 'face';
    if (reusableFaceWorker && !warmOnly && !gimbalState.trackingActive && setFaceTrackerActive(true)) {
      gimbalTrackStopRequested = false;
      gimbalTrackTarget = null;
      gimbalTrackHolding = true;
      gimbalTrackLastTargetAt = 0;
      gimbalTrackCommandPauseUntil = 0;
      resetGimbalTrackMotionState();
      gimbalState.trackingActive = true;
      gimbalState.trackWorkerActive = true;
      gimbalState.mode = 'track';
      updateGimbalTrackStatus({ status: 'resuming', mode: 'face', message: gimbalTrackLostMessage('face'), workerActive: true, warm: true });
      addLog('GIMBAL', `Tracking resumed mode=face profile=${GIMBAL_FACE_PROFILE_NAME} imgsz=${GIMBAL_FACE_IMGSZ}`);
      return { ok: true, resumed: true, warm: true, mode: 'face', detector: String(GIMBAL_FACE_TRACK.detector || 'yolo_face') };
    }
    if (reusableFaceWorker) {
      return { ok: true, alreadyRunning: true, warm: true, mode: gimbalState.trackMode };
    }
    const previousWorker = gimbalTrackProcess;
    followFusionOwnsTracker = false;
    gimbalTrackProcess = null;
    try { previousWorker.kill('SIGTERM'); } catch (_) {}
    cleanupStaleGimbalTrackWorkers(`switch-${gimbalState.trackMode}-to-${requestedMode}`);
  }
  if (gimbalTrackRestartTimer) {
    clearTimeout(gimbalTrackRestartTimer);
    gimbalTrackRestartTimer = null;
  }
  gimbalTrackStopRequested = false;
  gimbalState.trackMode = requestedMode;
  cleanupStaleGimbalTrackWorkers(`start-${requestedMode}`);
  const sharedSource = `http://127.0.0.1:${GIMBAL_STREAM_PROXY_PORT}/stream.mjpg`;
  let detector = requestedMode;
  let source = sharedSource;
  let trackerThreadLimit = 2;
  let script;
  let args;
  if (requestedMode === 'swimmer') {
    const swimmer = gimbalConfig.swimmer || {};
    detector = String(swimmer.swimmer_detector || swimmer.detector || 'swimmer').trim().toLowerCase();
    source = String(swimmer.source || sharedSource);
    script = path.join(PROJECT_ROOT, 'scripts', 'infer_video.py');
    if (!fs.existsSync(script)) return { ok: false, error: 'infer_video swimmer tracker script not found' };
    const swimmerLoopHz = Math.max(1, Number(swimmer.loop_hz ?? 10) || 10);
    const swimmerMaxCoastFrames = Number.isFinite(Number(swimmer.max_coast_seconds))
      ? Math.max(1, Math.round(Number(swimmer.max_coast_seconds) * swimmerLoopHz))
      : Math.max(1, Math.round(Number(swimmer.max_coast ?? 45) || 45));
    trackerThreadLimit = Math.max(1, Math.round(Number(swimmer.detector_threads ?? 2) || 2));
    args = ['-u', script,
      '--source', source,
      '--weights', String(swimmer.weights || 'scripts/best.pt'),
      '--tracker', String(swimmer.tracker || 'scripts/bytetrack_swimmer.yaml'),
      '--conf', String(swimmer.conf ?? 0.1),
      '--iou', String(swimmer.iou ?? 0.5),
      '--imgsz', String(swimmer.imgsz ?? 640),
      '--device', String(swimmer.device ?? '0'),
      '--loop-hz', String(swimmerLoopHz),
      '--q', String(swimmer.q ?? 1.0),
      '--r', String(swimmer.r ?? 50.0),
      '--max-coast', String(swimmerMaxCoastFrames),
      '--reid-sim', String(swimmer.reid_sim ?? 0.5),
      '--gate-dist', String(swimmer.gate_dist ?? 140.0),
      '--gate-scale', String(swimmer.gate_scale ?? 2.2),
      '--smooth-alpha', String(swimmer.smooth_alpha ?? 0.3),
      '--max-center-speed', String(swimmer.max_center_speed ?? 800.0),
      '--max-size-rate', String(swimmer.max_size_rate ?? 1.0),
      '--hold-x-px', String(swimmer.hold_x_px ?? 360.0),
      '--hold-y-px', String(swimmer.hold_y_px ?? 600.0),
      '--hold-release', String(swimmer.hold_release ?? 150.0),
      '--conf-lock', String(swimmer.conf_lock ?? 0.35),
      '--size-tol', String(swimmer.size_tol ?? 0.35),
      '--vft-alpha', String(swimmer.vft_alpha ?? 0.35),
      '--deadzone-beta', String(swimmer.deadzone_beta ?? 0.15),
      '--center-median-window', String(swimmer.center_median_window ?? 11)
    ];
  } else {
    const face = gimbalConfig.face || {};
    detector = String(face.detector || 'yolo_face').trim().toLowerCase();
    source = String(face.source || sharedSource);
    script = path.join(PROJECT_ROOT, 'scripts', 'face_track.py');
    if (!fs.existsSync(script)) return { ok: false, error: 'face tracker script not found' };
    trackerThreadLimit = Math.max(1, Math.round(Number(face.detector_threads ?? 2) || 2));
    args = ['-u', script,
      '--source', source,
      '--model', String(face.model || 'scripts/models/yolov8n-face-lindevs.pt'),
      '--fallback-model', String(face.fallback_model || 'scripts/models/yolov8n-face-lindevs.pt'),
      '--detector', detector,
      '--conf', String(face.conf ?? 0.45),
      '--iou', String(face.iou ?? 0.35),
      '--imgsz', String(GIMBAL_FACE_IMGSZ),
      '--loop-hz', String(face.loop_hz ?? 25),
      '--input-width', String(face.input_width ?? 320),
      '--input-height', String(face.input_height ?? 240),
      '--smooth-alpha', String(face.smooth_alpha ?? 0.82),
      '--max-center-speed', String(face.max_center_speed ?? 3300),
      '--static-jitter-px', String(face.static_jitter_px ?? 6),
      '--fast-move-px', String(face.fast_move_px ?? 55),
      '--prediction-seconds', String(face.prediction_seconds ?? 0.07),
      '--flow-scale', String(face.flow_scale ?? 0.35),
      '--flow-threads', String(face.flow_threads ?? 2),
      '--detector-threads', String(face.detector_threads ?? 2),
      '--max-coast-seconds', String(face.max_coast_seconds ?? 2)
    ];
    if (warmOnly) args.push('--start-paused');
    if (!GIMBAL_FACE_PREWARM) args.push('--no-prewarm');
    if (face.tracker) {
      args.push('--tracker', String(face.tracker));
    }
  }
  try {
    const trackerThreadLimitText = String(trackerThreadLimit);
    const workerEpoch = randomUUID();
    const modeGeneration = ++experimentTrackGeneration;
    const childEnv = {
      ...process.env,
      MANTA_WORKER_EPOCH: workerEpoch,
      MANTA_MODE_GENERATION: String(modeGeneration),
      MANTA_TRACK_THREADS: trackerThreadLimitText,
      OMP_NUM_THREADS: trackerThreadLimitText,
      OPENBLAS_NUM_THREADS: trackerThreadLimitText,
      MKL_NUM_THREADS: trackerThreadLimitText,
      VECLIB_MAXIMUM_THREADS: trackerThreadLimitText,
      NUMEXPR_NUM_THREADS: trackerThreadLimitText,
      TORCH_NUM_THREADS: trackerThreadLimitText,
      OPENCV_OPENCL_RUNTIME: 'disabled'
    };
    const child = spawn(PYTHON_EXEC, args, { cwd: PROJECT_ROOT, stdio: ['pipe', 'pipe', 'pipe'], env: childEnv });
    const worker = { worker_epoch: workerEpoch, mode_generation: modeGeneration, detector: requestedMode };
    experimentTrackWorker = worker;
    if (!warmOnly) experimentLive?.visionWorker('start', worker);
    gimbalTrackProcess = child;
    followFusionOwnsTracker = requestedMode === 'swimmer' && options.followFusion === true;
    gimbalTrackTarget = null;
    gimbalTrackHolding = true;
    gimbalTrackLastTargetAt = 0;
    gimbalTrackCommandPauseUntil = 0;
    resetGimbalTrackMotionState();
    gimbalState.trackingActive = !warmOnly;
    gimbalState.trackWorkerActive = true;
    gimbalState.mode = warmOnly ? 'idle' : 'track';
    updateGimbalTrackStatus({ status: warmOnly ? 'warming' : 'starting', mode: requestedMode, message: warmOnly ? 'warming face detector' : gimbalTrackLostMessage(), workerActive: true, warm: warmOnly });
    let stdoutBuf = '';
    child.stdout.on('data', (data) => {
      stdoutBuf += String(data);
      let index;
      while ((index = stdoutBuf.indexOf('\n')) !== -1) {
        const line = stdoutBuf.slice(0, index).trim();
        stdoutBuf = stdoutBuf.slice(index + 1);
        if (!line) continue;
        if (line.startsWith('FRAME_RESULT:')) {
          try {
            const result = JSON.parse(line.slice(13));
            if (result.worker_epoch === workerEpoch) experimentLive?.visionResult(result, {
              frame_id: result.frame_id || null, stream_epoch: result.stream_epoch || null,
              obs_ns: result.obs_ns || null, time_kind: result.time_kind || 'unknown',
              primary: child === gimbalTrackProcess && gimbalState.trackingActive
                && result.mode_generation === experimentTrackGeneration
            });
          } catch (error) { addLog('GIMBAL_TRACK_ERR', error.message); }
          continue;
        }
        if (child !== gimbalTrackProcess) {
          continue;
        }
        if (line.startsWith('{')) {
          try {
            const event = JSON.parse(line);
            addLog('GIMBAL_TRACK', line);
            if (event.event === 'ready') {
              updateGimbalTrackStatus({
                status: gimbalState.trackingActive ? 'starting' : 'warm',
                mode: requestedMode,
                message: gimbalState.trackingActive ? gimbalTrackLostMessage() : 'face detector warm',
                workerActive: true,
                warm: true,
                warmupMs: Number(event.warmup_ms || 0),
                detector: event.detector || detector,
                imgsz: Number(event.imgsz || GIMBAL_FACE_IMGSZ),
                profile: GIMBAL_FACE_PROFILE_NAME
              });
            }
          } catch (_) {}
          continue;
        }
        if (line.startsWith('CONTROL:')) {
          addLog('GIMBAL_TRACK', line);
          continue;
        }
        if (gimbalTrackStopRequested || !gimbalState.trackingActive) continue;
        if (line.startsWith('TARGET:')) {
          try {
            const target = JSON.parse(line.slice(7));
            const sent = sendGimbalTrackDelta(target.dx, target.dy, target.vx, target.vy, target);
            const lockedLabel = requestedMode === 'swimmer' ? 'SWIMMER LOCKED' : 'FACE LOCKED';
            const message = { ...target, mode: requestedMode, commandDx: sent.x, commandDy: sent.y, predictedDx: sent.predictedX, predictedDy: sent.predictedY, targetSpeed: sent.targetSpeed, rawVx: sent.rawVx, rawVy: sent.rawVy, filteredVx: sent.filteredVx, filteredVy: sent.filteredVy, leadMs: sent.leadMs, detectorAgeMs: sent.detectorAgeMs, angleGain: sent.angleGain, rateX: sent.rateX, rateY: sent.rateY, desiredRateX: sent.desiredRateX ?? sent.rateX, desiredRateY: sent.desiredRateY ?? sent.rateY, holdMs: sent.holdMs || 0, axis: sent.axis || '', pulse: Boolean(sent.pulse), smooth: Boolean(sent.smooth), gated: Boolean(sent.gated), limited: Boolean(sent.limited), locked: true, message: target.message || lockedLabel, workerActive: true, timestamp: Date.now() };
            gimbalState.lastTarget = message;
            if (requestedMode === 'swimmer') {
              swimmerVisionSample = captureSwimmerVisionSample(message, gimbalState.feedback, {
                protocol: GIMBAL_PROTOCOL, connected: gimbalState.connected
              });
            }
            updateGimbalTrackStatus({ ...message, status: target.status || 'track', detections: Number(target.detections || 0) });
            emitDashboardState('gimbal_target', message);
          } catch (error) {
            addLog('GIMBAL_ERR', `Invalid target output: ${error.message}`);
          }
        } else if (line.startsWith('STATUS:')) {
          try {
            const status = JSON.parse(line.slice(7));
            holdGimbalTrackIdle(`${requestedMode}-not-found`);
            updateGimbalTrackStatus({ ...status, mode: requestedMode, locked: false, message: status.message || gimbalTrackLostMessage(), workerActive: true });
          } catch (error) {
            addLog('GIMBAL_ERR', `Invalid tracker status: ${error.message}`);
          }
        } else {
          addLog('GIMBAL_TRACK', line);
        }
      }
    });
    child.stderr.on('data', (data) => addLog('GIMBAL_TRACK_ERR', String(data).trimEnd()));
    child.on('exit', (code, signalName) => {
      addLog('GIMBAL_TRACK', `Tracker exited code=${code} signal=${signalName || ''}`);
      if (child !== gimbalTrackProcess) return;
      if (!gimbalTrackStopRequested && gimbalState.trackingActive) {
        experimentLive?.visionWorker('failed', { ...worker, mode_generation: experimentTrackGeneration });
      }
      gimbalTrackProcess = null;
      gimbalState.trackWorkerActive = false;
      if (!gimbalTrackStopRequested && gimbalState.trackingActive) {
        holdGimbalTrackIdle(`${requestedMode}-worker-exit`);
        updateGimbalTrackStatus({ status: 'worker_exit', mode: requestedMode, message: gimbalTrackLostMessage(), code, signal: signalName || '', workerActive: false });
        gimbalTrackRestartTimer = setTimeout(() => {
          gimbalTrackRestartTimer = null;
          if (!gimbalTrackStopRequested && gimbalState.trackingActive) {
            startGimbalTracking({ mode: gimbalState.trackMode, followFusion: followFusionOwnsTracker });
          }
        }, 1000);
        return;
      }
      gimbalState.trackingActive = false;
      if (gimbalState.mode === 'track') {
        gimbalState.mode = 'idle';
        gimbalLastFrame = buildGimbalFrame();
      }
      updateGimbalTrackStatus({ status: 'stopped', message: 'idle', workerActive: false });
    });
    addLog('GIMBAL', `${warmOnly ? 'Tracking worker warming' : 'Tracking started'} mode=${requestedMode} detector=${detector} source=${source} profile=${requestedMode === 'face' ? GIMBAL_FACE_PROFILE_NAME : 'n/a'} imgsz=${requestedMode === 'face' ? GIMBAL_FACE_IMGSZ : 'n/a'}`);
    return { ok: true, warmOnly, mode: requestedMode, detector, profile: requestedMode === 'face' ? GIMBAL_FACE_PROFILE_NAME : '', imgsz: requestedMode === 'face' ? GIMBAL_FACE_IMGSZ : null };
  } catch (error) {
    return { ok: false, error: error.message };
  }
}

async function readHostBoardTemperature() {
  try {
    const entries = await fs.promises.readdir(THERMAL_CLASS_DIR, { withFileTypes: true });
    const readings = await Promise.all(entries.filter((entry) => entry.name.startsWith('thermal_zone'))
      .map(async (entry) => {
        try { const raw = Number((await fs.promises.readFile(path.join(THERMAL_CLASS_DIR, entry.name, 'temp'), 'utf8')).trim());
          return raw > 1000 ? raw / 1000 : raw;
        } catch (_) { return NaN; }
      }));
    const valid = readings.filter((value) => Number.isFinite(value) && value >= -40 && value <= 150);
    return valid.length ? Math.max(...valid) : null;
  } catch (_) { return null; }
}

async function refreshHostBoardTemperature() {
  const nextTemperature = await readHostBoardTemperature();
  const previousTemperature = systemState.telemetry.temperature.hostBoard;
  if (Number.isFinite(nextTemperature) && (previousTemperature === null || Math.abs(nextTemperature - previousTemperature) >= 0.2)) {
    systemState.telemetry.temperature.hostBoard = nextTemperature;
    emitTelemetryUpdate();
  }
}

const recordingConfig = config.recordings || {};
const frameBroker = `http://127.0.0.1:${GIMBAL_STREAM_PROXY_PORT}`;
const recordingPython = process.env.MANTA_RECORDING_PYTHON ||
  (fs.existsSync(path.join(PROJECT_ROOT, '.venv', 'bin', 'python')) ? path.join(PROJECT_ROOT, '.venv', 'bin', 'python')
    : process.env.PYTHON_EXEC || 'python3');
let recordingBootId = null;
try { recordingBootId = fs.readFileSync('/proc/sys/kernel/random/boot_id', 'utf8').trim(); } catch (_) {}
const recordingAlignment = new MediaAlignment({
  projectRoot: PROJECT_ROOT, indexDirectory: path.join(experimentLoggerConfig.directory, 'clip_indexes'),
  directory: RECORDINGS_DIR, python: recordingPython, bootId: recordingBootId,
  codec: gimbalVideoConfig.aligned_codec || 'libx264', fps: Math.max(1, Math.round(gimbalVideoConfig.fps || 25)),
  ffprobe: process.env.FFPROBE_BIN || 'ffprobe', getSessionId: () => experimentLive?.session || null,
  onClip: clip => experimentLive?.event('video', 'record_phase', {
    clip_id: clip.clip_id, recording_id: clip.recording_id, message: clip.reason?.message || '录像段已检查',
    level: clip.index_state === 'failed' ? 'error' : 'info', code: clip.reason?.code || null
  }, { ...clip, operation: 'clip_index' })
});
const mediaPreviewDemand = createPreviewDemand(active => experimentLive?.videoDemand(active));
const closeMediaFrameSubscription = !SIMULATION_MODE && gimbalVideoConfig.shared_frame_alignment !== false
  ? subscribeMediaFrames(`${frameBroker}/_frame-events`, metadata => experimentLive?.mediaFrame(metadata)) : () => {};
const gimbalRecorder = new GimbalRecording({ alignment: recordingAlignment, binary: FFMPEG_BIN,
  startupTimeoutMs: recordingConfig.startup_timeout_ms, stallTimeoutMs: recordingConfig.stall_timeout_ms,
  segmentSeconds: recordingConfig.segment_seconds,
  onChange: () => {
    const state = buildRecordingState();
    io.emit('gimbal_recording_state', state);
    experimentLive?.recordState(state);
  }, log: message => addLog('GIMBAL_REC', message) });
let recordingStartPending = null;
let recordingControlBusy = false;

function recordingTimestamp(date = new Date()) {
  const pad = (value) => String(value).padStart(2, '0');
  return `${date.getFullYear()}${pad(date.getMonth() + 1)}${pad(date.getDate())}_${pad(date.getHours())}${pad(date.getMinutes())}${pad(date.getSeconds())}`;
}

function sanitizeRecordingName(value, fallback = recordingTimestamp()) {
  const raw = String(value || fallback).trim();
  const cleaned = raw
    .replace(/\.[a-z0-9]+$/i, '')
    .replace(/[\\/:*?"<>|]+/g, '-')
    .replace(/\s+/g, '_')
    .replace(/[^a-zA-Z0-9._\-\u4e00-\u9fff]/g, '')
    .replace(/_+/g, '_')
    .replace(/-+/g, '-')
    .replace(/^[._-]+|[._-]+$/g, '');
  return cleaned || fallback;
}

function uniqueRecordingPath(baseName) {
  const safe = sanitizeRecordingName(baseName);
  let candidate = path.join(RECORDINGS_DIR, `${safe}.mp4`);
  let index = 2;
  while (fs.existsSync(candidate)) {
    candidate = path.join(RECORDINGS_DIR, `${safe}_${index}.mp4`);
    index += 1;
  }
  return candidate;
}

function resolveRecordingPath(fileName) {
  const base = path.basename(String(fileName || ''));
  if (!base || !base.toLowerCase().endsWith('.mp4')) return null;
  const resolved = path.resolve(RECORDINGS_DIR, base);
  if (!resolved.startsWith(RECORDINGS_DIR + path.sep)) return null;
  return resolved;
}

function publicBaseUrl(req) {
  if (!req || !req.headers) return '';
  const proto = String(req.headers['x-forwarded-proto'] || req.protocol || 'http').split(',')[0].trim() || 'http';
  const host = String(req.headers['x-forwarded-host'] || req.headers.host || '').split(',')[0].trim();
  return host ? `${proto}://${host}` : '';
}

function recordingFileInfo(filePath, baseUrl = '') {
  const stat = fs.statSync(filePath);
  const name = path.basename(filePath);
  const streamPath = `/api/gimbal/recordings/${encodeURIComponent(name)}/stream`;
  const downloadPath = `/api/gimbal/recordings/${encodeURIComponent(name)}/download`;
  return {
    ...(gimbalRecorder.clips.get(name) || {}),
    name,
    title: name.replace(/\.mp4$/i, ''),
    size: stat.size,
    modifiedAt: stat.mtime.toISOString(),
    createdAt: stat.birthtime.toISOString(),
    url: `${baseUrl}${streamPath}`,
    downloadUrl: `${baseUrl}${downloadPath}`,
    relativeUrl: streamPath,
    relativeDownloadUrl: downloadPath
  };
}

function listGimbalRecordings(baseUrl = '') {
  if (!fs.existsSync(RECORDINGS_DIR)) return [];
  return fs.readdirSync(RECORDINGS_DIR)
    .filter((name) => name.toLowerCase().endsWith('.mp4'))
    .map((name) => path.join(RECORDINGS_DIR, name))
    .filter(filePath => {
      const name = path.basename(filePath);
      return fs.existsSync(filePath) && fs.statSync(filePath).size > 0 &&
        !gimbalRecorder.isOpen(name) && gimbalRecorder.clips.get(name)?.phase !== 'failed';
    })
    .map((filePath) => recordingFileInfo(filePath, baseUrl))
    .sort((a, b) => String(b.modifiedAt).localeCompare(String(a.modifiedAt)));
}

function isGimbalRecordingActive() {
  return gimbalRecorder.state().active;
}

function buildRecordingState() {
  const state = gimbalRecorder.state();
  return {
    ...state, elapsed_ms: state.current?.elapsedMs ?? null,
    directory: RECORDINGS_DIR,
    input: GIMBAL_RECORD_INPUT
  };
}

async function selectRecordingInput(input) {
  recordingAlignment.source = null;
  if (gimbalVideoConfig.shared_frame_alignment === false || !input.startsWith('rtsp://') || input !== GIMBAL_VIDEO_INPUT) return;
  const status = await fetch(`${frameBroker}/healthz`, { signal: AbortSignal.timeout(750), cache: 'no-store' })
    .then(reply => reply.ok ? reply.json() : null).catch(() => null);
  if (status?.shared_frame_alignment && status.inputUrl === input) recordingAlignment.source = `${frameBroker}/_record.mjpg`;
}

function startGimbalRecording(options = {}) {
  if (isGimbalRecordingActive()) return { ok: true, alreadyRunning: true, recording: buildRecordingState().current };
  const outputPath = uniqueRecordingPath(options.name || recordingTimestamp());
  const input = String(options.input || GIMBAL_RECORD_INPUT || GIMBAL_VIDEO_INPUT);
  try {
    gimbalRecorder.start({ outputPath, input, codec: GIMBAL_RECORD_CODEC, bitrate: GIMBAL_RECORD_BITRATE,
      transport: String(gimbalVideoConfig.rtsp_transport || 'tcp') });
    return { ok: true, recording: buildRecordingState().current };
  } catch (error) {
    return { ok: false, error: error.message };
  }
}

async function stopGimbalRecording() {
  const stopped = buildRecordingState().current;
  await gimbalRecorder.stop();
  return { ok: true, recording: stopped };
}

app.get('/api/camera/snapshot', async (req, res) => {
  const localSnapshotUrl = String(cameraConfig.local_source_url || 'http://127.0.0.1:8090/snapshot.jpg');

  try {
    const response = await fetch(localSnapshotUrl, { cache: 'no-store' });
    if (!response.ok) {
      res.status(response.status).json({ success: false, message: `Camera snapshot unavailable: HTTP ${response.status}` });
      return;
    }

    const buffer = Buffer.from(await response.arrayBuffer());
    res.setHeader('Content-Type', response.headers.get('content-type') || 'image/jpeg');
    res.setHeader('Cache-Control', 'no-store, no-cache, must-revalidate');
    res.send(buffer);
  } catch (error) {
    res.status(503).json({ success: false, message: `Camera snapshot unavailable: ${error.message}` });
  }
});

app.get('/api/camera/stream', async (req, res) => {
  const localStreamUrl = String(cameraConfig.local_stream_url || 'http://127.0.0.1:8090/stream.mjpg');
  let upstreamUrl;
  try {
    upstreamUrl = new URL(localStreamUrl);
  } catch (error) {
    res.status(500).json({ success: false, message: `Invalid camera stream URL: ${error.message}` });
    return;
  }

  const client = upstreamUrl.protocol === 'https:' ? https : http;
  const upstreamReq = client.request(
    upstreamUrl,
    {
      method: 'GET',
      headers: {
        accept: 'multipart/x-mixed-replace'
      }
    },
    (upstreamRes) => {
      if (upstreamRes.statusCode && upstreamRes.statusCode >= 400) {
        res.status(upstreamRes.statusCode).json({ success: false, message: `Camera stream unavailable: HTTP ${upstreamRes.statusCode}` });
        upstreamRes.resume();
        return;
      }

      res.status(200);
      res.setHeader('Content-Type', upstreamRes.headers['content-type'] || 'multipart/x-mixed-replace; boundary=ffmpeg');
      res.setHeader('Cache-Control', 'no-store, no-cache, must-revalidate');
      res.setHeader('Connection', 'keep-alive');
      if (!res.headersSent) {
        res.flushHeaders();
      }

      upstreamRes.pipe(res);
      upstreamRes.on('error', () => {
        if (!res.writableEnded) {
          res.end();
        }
      });
    }
  );

  upstreamReq.on('error', (error) => {
    if (!res.headersSent) {
      res.status(503).json({ success: false, message: `Camera stream unavailable: ${error.message}` });
      return;
    }
    if (!res.writableEnded) {
      res.end();
    }
  });

  req.on('close', () => {
    upstreamReq.destroy();
  });

  upstreamReq.end();
});

app.get('/api/gimbal/video/stream', (_req, res) => {
  res.redirect(307, '/api/gimbal/stream');
});

app.get('/api/gimbal/stream', async (req, res) => {
  mediaPreviewDemand.trackResponse(res);
  let upstreamUrl;
  try {
    upstreamUrl = new URL(GIMBAL_LOCAL_STREAM_URL);
  } catch (error) {
    res.status(500).json({ success: false, message: `Invalid gimbal stream URL: ${error.message}` });
    return;
  }

  const client = upstreamUrl.protocol === 'https:' ? https : http;
  const upstreamReq = client.request(
    upstreamUrl,
    {
      method: 'GET',
      headers: {
        accept: 'multipart/x-mixed-replace'
      }
    },
    (upstreamRes) => {
      if (upstreamRes.statusCode && upstreamRes.statusCode >= 400) {
        res.status(upstreamRes.statusCode).json({ success: false, message: `Gimbal stream unavailable: HTTP ${upstreamRes.statusCode}` });
        upstreamRes.resume();
        return;
      }

      res.status(200);
      res.setHeader('Content-Type', upstreamRes.headers['content-type'] || 'multipart/x-mixed-replace; boundary=ffmpeg');
      res.setHeader('Cache-Control', 'no-store, no-cache, must-revalidate');
      res.setHeader('Connection', 'keep-alive');
      if (!res.headersSent) {
        res.flushHeaders();
      }

      upstreamRes.pipe(res);
      upstreamRes.on('error', () => {
        if (!res.writableEnded) {
          res.end();
        }
      });
    }
  );

  upstreamReq.on('error', (error) => {
    if (!res.headersSent) {
      res.status(503).json({ success: false, message: `Gimbal stream unavailable: ${error.message}` });
      return;
    }
    if (!res.writableEnded) {
      res.end();
    }
  });

  req.on('close', () => {
    upstreamReq.destroy();
  });

  upstreamReq.end();
});

function validateChannelAndPwm(channel, pwm) {
  const normalizedChannel = Number(channel);
  const normalizedPwm = Number(pwm);

  if (!Number.isInteger(normalizedChannel) || normalizedChannel < 1 || normalizedChannel > 8) {
    return { ok: false, error: 'Invalid channel, must be an integer between 1 and 8' };
  }

  if (!enabledChannels.has(normalizedChannel)) {
    return { ok: false, error: `Channel ${normalizedChannel} is disabled in config` };
  }

  if (!Number.isFinite(normalizedPwm) || normalizedPwm < PWM_MIN || normalizedPwm > PWM_MAX) {
    return { ok: false, error: `PWM out of range (${PWM_MIN}-${PWM_MAX})` };
  }

  return {
    ok: true,
    channel: normalizedChannel,
    pwm: Math.round(normalizedPwm)
  };
}

function pwmToSignedRange(pwm, minimum, maximum) {
  const delta = Number(pwm) - PWM_CENTER;
  if (delta >= 0) {
    return delta * Number(maximum) / Math.max(1, PWM_MAX - PWM_CENTER);
  }
  return delta * Math.abs(Number(minimum)) / Math.max(1, PWM_CENTER - PWM_MIN);
}

function handleMotorControl(channel, pwm, sourceLabel = 'UNKNOWN') {
  const validation = validateChannelAndPwm(channel, pwm);
  if (!validation.ok) {
    return validation;
  }

  const { channel: validChannel, pwm: validPwm } = validation;
  if ((uwbFollowState.active || uwbFollowTransitionBusy || uwbFollowState.autoResumePending) && validPwm !== PWM_CENTER) {
    stopUwbFollow('manual_override', { disarm: uwbFollowTransitionBusy });
  }
  refreshHardwareState();
  if (!systemState.isConnected && validPwm !== PWM_CENTER) {
    return { ok: false, error: 'Pixhawk heartbeat is offline; non-neutral motor command rejected' };
  }
  const leftKey = `ch${ROVER_LEFT_CHANNEL}`;
  const rightKey = `ch${ROVER_RIGHT_CHANNEL}`;

  systemState.motorStatus[`ch${validChannel}`] = validPwm;
  const leftPwm = toPwm(systemState.motorStatus[leftKey] ?? PWM_CENTER);
  const rightPwm = toPwm(systemState.motorStatus[rightKey] ?? PWM_CENTER);
  const throttlePwm = toPwm((leftPwm + rightPwm) / 2);
  const steeringPwm = toPwm(PWM_CENTER + (leftPwm - rightPwm) / 2);
  const result = applyRoverControl({
    throttle: pwmToSignedRange(throttlePwm, ROVER_THROTTLE_MIN, ROVER_THROTTLE_MAX),
    steering: pwmToSignedRange(steeringPwm, ROVER_STEERING_MIN, ROVER_STEERING_MAX)
  }, sourceLabel);
  if (!result.ok) return result;

  io.emit('motor_update', {
    channel: validChannel,
    pwm: validPwm,
    timestamp: new Date().toISOString()
  });

  addLog(
    'MOTOR',
    `${sourceLabel} set Main${validChannel}=${validPwm}us via Pixhawk mixer (left=${leftPwm}, right=${rightPwm})`
  );
  return { ok: true, translatedTo: ROVER_CONTROL_PROTOCOL };
}

function normalizeRoverControl(input = {}) {
  const throttleRaw = asFiniteNumber(input.throttle, 0);
  const steeringRaw = asFiniteNumber(input.steering, 0);

  const throttle = clamp(
    throttleRaw,
    Math.max(ROVER_THROTTLE_MIN, -ROVER_MANUAL_THROTTLE_LIMIT),
    Math.min(ROVER_THROTTLE_MAX, ROVER_MANUAL_THROTTLE_LIMIT)
  );
  const steering = clamp(
    steeringRaw,
    Math.max(ROVER_STEERING_MIN, -ROVER_MANUAL_STEERING_LIMIT),
    Math.min(ROVER_STEERING_MAX, ROVER_MANUAL_STEERING_LIMIT)
  );

  const throttleScale = (PWM_MAX - PWM_CENTER) / Math.max(Math.abs(ROVER_THROTTLE_MIN), Math.abs(ROVER_THROTTLE_MAX));
  const steeringScale = (PWM_MAX - PWM_CENTER) / Math.max(Math.abs(ROVER_STEERING_MIN), Math.abs(ROVER_STEERING_MAX));

  const leftPwm = toPwm(PWM_CENTER + throttle * throttleScale + steering * steeringScale);
  const rightPwm = toPwm(PWM_CENTER + throttle * throttleScale - steering * steeringScale);

  return {
    throttle,
    steering,
    leftPwm,
    rightPwm,
    clamped: throttle !== throttleRaw || steering !== steeringRaw
  };
}

let lastRoverCommandAt = 0;
let manualRoverSource = 'WEB';

function sendManualRoverOutput(controlInput = {}, sourceLabel = manualRoverSource) {
  const normalized = normalizeRoverControl(controlInput);
  sendMavlinkCommand('ROVER_DRIVE', {
    throttle: normalized.throttle,
    steering: normalized.steering,
    protocol: ROVER_CONTROL_PROTOCOL,
    motorTargetSemantics: true
  });

  systemState.roverControl = {
    throttle: normalized.throttle,
    steering: normalized.steering,
    leftPwm: normalized.leftPwm,
    rightPwm: normalized.rightPwm
  };
  systemState.motorStatus[`ch${ROVER_LEFT_CHANNEL}`] = normalized.leftPwm;
  systemState.motorStatus[`ch${ROVER_RIGHT_CHANNEL}`] = normalized.rightPwm;

  emitDashboardState('rover_control_update', {
    ...systemState.roverControl,
    source: sourceLabel,
    timestamp: new Date().toISOString()
  });
  return normalized;
}

function applyRoverControl(controlInput = {}, sourceLabel = 'WEB') {
  for (const axis of ['throttle', 'steering']) {
    const value = controlInput?.[axis];
    if (value !== undefined && (typeof value !== 'number' || !Number.isFinite(value))) {
      return { ok: false, error: `Invalid ${axis}; a finite number is required` };
    }
  }
  const requested = normalizeRoverControl(controlInput);
  refreshHardwareState();
  const neutralCommand = requested.throttle === 0 && requested.steering === 0;
  if (!systemState.isConnected && !neutralCommand) {
    addLog('ERROR', `${sourceLabel} non-neutral drive command rejected: Pixhawk heartbeat offline`);
    return { ok: false, error: 'Pixhawk heartbeat is offline; drive command rejected' };
  }
  if (!neutralCommand && systemState.telemetry.pilotSteering?.ready !== true) {
    return { ok: false, error: 'Waiting for Pixhawk PILOT_STEER_TYPE; manual propulsion held neutral' };
  }
  if (!neutralCommand && systemState.telemetry.armed !== true) {
    return { ok: false, error: 'Pixhawk is disarmed; arm before requesting propulsion' };
  }
  if (!neutralCommand && systemState.telemetry.imuCalibration?.active) {
    return { ok: false, error: 'IMU calibration is active; propulsion is locked' };
  }
  if (!neutralCommand && (uwbFollowState.active || uwbFollowTransitionBusy || uwbFollowState.autoResumePending)) {
    stopUwbFollow('manual_override', { disarm: uwbFollowTransitionBusy });
    return { ok: false, error: 'Automatic follow stopped; select manual mode before driving' };
  }
  if (!neutralCommand && String(systemState.telemetry.flightMode).toUpperCase() !== 'MANUAL') {
    return { ok: false, error: 'Select MANUAL flight mode before requesting manual propulsion' };
  }
  const target = normalizeRoverControl({
    throttle: shapeRoverAxis(requested.throttle, {
      limit: ROVER_MANUAL_THROTTLE_LIMIT,
      deadband: ROVER_MANUAL_THROTTLE_DEADBAND,
      expo: ROVER_MANUAL_INPUT_EXPO
    }),
    steering: shapeRoverAxis(requested.steering, {
      limit: ROVER_MANUAL_STEERING_LIMIT,
      deadband: ROVER_MANUAL_STEERING_DEADBAND,
      expo: ROVER_MANUAL_INPUT_EXPO
    })
  });
  manualRoverSlew.setTarget({ ...target, rawThrottle: requested.throttle, rawSteering: requested.steering });
  manualRoverSource = sourceLabel;
  lastRoverCommandAt = Date.now();

  if (requested.clamped) {
    addLog('SAFETY', `${sourceLabel} command clamped to throttle=${requested.throttle}, steering=${requested.steering}`);
  }

  return {
    ok: true,
    ...systemState.roverControl,
    targetThrottle: target.throttle,
    targetSteering: target.steering,
    clamped: requested.clamped
  };
}

function publishNeutralRoverControl(source = 'SAFETY') {
  traditionalManualPropulsion.reset(Date.now());
  neuralManualPropulsion.reset(Date.now());
  manualRoverSlew.reset(Date.now());
  systemState.roverControl = {
    throttle: 0,
    steering: 0,
    leftPwm: PWM_CENTER,
    rightPwm: PWM_CENTER
  };
  systemState.motorStatus[`ch${ROVER_LEFT_CHANNEL}`] = PWM_CENTER;
  systemState.motorStatus[`ch${ROVER_RIGHT_CHANNEL}`] = PWM_CENTER;
  lastRoverCommandAt = Date.now();
  emitDashboardState('rover_control_update', {
    ...systemState.roverControl,
    source,
    timestamp: new Date().toISOString()
  });
}

function forceNeutralRoverControl(source = 'SAFETY', reason = source) {
  sendMavlinkCommand('ROVER_DRIVE', {
    throttle: 0,
    steering: 0,
    protocol: ROVER_CONTROL_PROTOCOL,
    reason
  });
  publishNeutralRoverControl(source);
}

function updateManualRoverSlew() {
  const now = Date.now();
  if (uwbFollowState.active && (uwbFollowState.controlMode === 'relative_acro' || uwbFollowState.relativeImuControl)) {
    if (now - lastRoverCommandAt > ROVER_COMMAND_TIMEOUT_MS) stopUwbFollow('command_lease_expired', { disarm: true });
    return;
  }
  if (uwbFollowState.active && uwbTrackingMethod === 'neural') {
    const output = neuralManualPropulsion.limiter.output;
    if ((output.throttle !== 0 || output.steering !== 0) && now - lastRoverCommandAt > ROVER_COMMAND_TIMEOUT_MS) {
      stopUwbFollow('command_lease_expired', { disarm: true });
    }
    return;
  }
  if (uwbFollowState.active || uwbFollowTransitionBusy) return;
  const target = manualRoverSlew.target || {};
  const targetNonNeutral = Number(target.throttle) !== 0 || Number(target.steering) !== 0;
  const outputNonNeutral = Number(manualRoverSlew.output?.throttle) !== 0 || Number(manualRoverSlew.output?.steering) !== 0;
  if (targetNonNeutral || outputNonNeutral) {
    refreshHardwareState();
    if (!systemState.isConnected || systemState.telemetry.armed !== true
      || systemState.telemetry.imuCalibration?.active
      || String(systemState.telemetry.flightMode).toUpperCase() !== 'MANUAL') {
      forceNeutralRoverControl('MANUAL_INTERLOCK', 'manual_control_unavailable');
      return;
    }
  }
  if (targetNonNeutral && now - lastRoverCommandAt > ROVER_COMMAND_TIMEOUT_MS) {
    addLog('SAFETY', `Rover command lease expired after ${ROVER_COMMAND_TIMEOUT_MS}ms; MANUAL_CONTROL neutralized`);
    forceNeutralRoverControl('ROVER_WATCHDOG', 'command_lease_expired');
    return;
  }

  const previous = { ...(manualRoverSlew.output || {}) };
  const output = manualRoverSlew.step(now);
  const changed = output.throttle !== previous.throttle || output.steering !== previous.steering;
  const nonNeutral = output.throttle !== 0 || output.steering !== 0;
  if (changed || nonNeutral) sendManualRoverOutput(output, `SLEW:${manualRoverSource}`);
}

function disarmAndReturnManual(reason = 'disarmed') {
  sendMavlinkCommand('DISARM', { reason });
  sendMavlinkCommand('SET_MODE', { mode: 'MANUAL', reason });
}

function sendUwbFollowStop(reason = 'stopped') {
  neuralManualPropulsion.reset(Date.now());
  forceNeutralRoverControl('UWB_STOP', reason);
}

function idleUwbFollowResult(reason, status = null, preflight = {}) {
  const controlMode = preflight.controlMode || uwbFollowControlMode;
  const guided = controlMode === 'guided_velocity';
  return {
    safe: false,
    status: status || undefined,
    reason,
    trackingMethod: uwbTrackingMethod,
    controlMode,
    requiredFlightMode: preflight.requiredFlightMode || (guided ? 'GUIDED' : controlMode === 'relative_manual' ? 'MANUAL' : controlMode === 'relative_acro' ? 'ACRO' : null),
    navigationAvailable: preflight.navigationAvailable === true,
    navigationReason: preflight.navigationReason || null,
    commandFrame: guided ? 'BODY_NED' : 'BODY_RELATIVE',
    relativeBodyM: { x: 0, y: 0 },
    forwardSpeedMps: 0,
    yawRateDegS: 0,
    yawRateRadS: 0,
    throttlePercent: 0,
    steeringDegrees: 0,
    velocityNed: { x: 0, y: 0 },
    desiredSpeedMps: 0
  };
}

function publishUwbFollowState(result, active = uwbFollowState.active) {
  uwbFollowState = {
    ...result,
    ...uwbAutoResume.snapshot(),
    followMode: result.followMode || uwbFollowController.followMode || 'rear',
    sideDistanceM: result.sideDistanceM ?? uwbFollowState.sideDistanceM ?? 2,
    trackingMethod: result.trackingMethod || uwbTrackingMethod,
    active,
    status: result.status || (active && result.safe ? 'tracking' : (result.reason === 'safety_distance' ? 'safety_stop' : 'stopped')),
    updatedAt: Date.now()
  };
  systemState.uwbFollow = uwbFollowState;
  if(result.safe===false && result.reason && result.reason!==experimentLive.protectionReason && active){
    experimentLive.event('fc','protection',{code:result.reason,message:result.reason},{control_mode:uwbFollowControlMode});
  }
  experimentLive.protectionReason=result.safe===false?result.reason:null;
  const last=experimentLive.samples.get('uwb');
  if(result.targetEstimate?.source==='predicted'&&last){
    experimentLive.local('uwb_pred',{uwb_pred_range_m:result.distanceM??null,uwb_pred_bearing_deg:result.bearingDeg??null},
      {based_on_sample_id:last.sample_id},{quality:'predicted'});
  }
  emitDashboardState('uwb_follow_update', uwbFollowState);
}

function buildUwbTestSample(result = uwbFollowState, event = 'sample', reason = null) {
  const telemetry = systemState.telemetry || {};
  const gps = telemetry.gps || {};
  const uwb = telemetry.uwb || {};
  const attitude = telemetry.attitude || {};
  const velocity = telemetry.velocity || {};
  const actualOutputs = telemetry.servoOutputs || {};
  const command = systemState.roverControl || {};
  const relative = result.relativeBodyM || {};
  return {
    event,
    follow_source: result.followSource ?? uwbVisionService.followSource,
    guidance_source: result.guidanceSource ?? (result.targetEstimate?.source === 'predicted' ? 'predicted' : result.safe ? 'uwb' : null),
    fusion_reason: result.fusionReason,
    target_source: result.targetEstimate?.source,
    target_last_measured_at: result.targetEstimate?.lastMeasuredAt,
    prediction_age_ms: result.targetEstimate?.predictionAgeMs,
    measurement_status: uwb.measurementStatus,
    measurement_rejection_reason: uwb.rejectionReason,
    measurement_nis: uwb.measurementNis,
    measurement_filter_uncertainty_m: result.targetEstimate?.measurementUncertaintyM,
    prediction_uncertainty_m: result.targetEstimate?.uncertaintyM,
    recovery_samples: result.targetEstimate?.recoverySamples,
    follow_status: result.status || '',
    follow_reason: reason || result.reason || '',
    control_mode: result.controlMode || uwbFollowControlMode,
    flight_mode: telemetry.flightMode || '',
    armed: telemetry.armed === true,
    gps_lat: gps.latitude,
    gps_lon: gps.longitude,
    gps_alt_m: gps.altitude,
    yaw_deg: attitude.yaw,
    yaw_rate_deg_s: attitude.yawRateDegS,
    velocity_north_mps: velocity.vx,
    velocity_east_mps: velocity.vy,
    uwb_distance_m: uwb.distanceM,
    uwb_azimuth_deg: uwb.azimuthDeg,
    uwb_elevation_deg: uwb.elevationDeg,
    path_active: result.pathFollowActive===true, path_reason:result.pathFollowReason,
    path_points:result.pathReference?.pointCount,path_length_m:result.pathReference?.pathLengthM,
    path_remaining_m:result.pathReference?.remainingM,path_cross_track_m:result.pathReference?.crossTrackErrorM,
    path_reference_speed_mps:result.pathReference?.desiredSpeedMps,
    target_relative_x_m: relative.x,
    target_relative_y_m: relative.y,
    bearing_deg: result.bearingDeg,
    control_bearing_deg: result.controlBearingDeg,
    guidance_bearing_deg: result.guidanceBearingDeg,
    cross_track_error_m: result.crossTrackErrorM,
    ilos_integral_ms: result.crossTrackIntegralMs,
    ilos_correction_deg: result.ilosCorrectionDeg,
    lookahead_m: result.lookaheadM,
    curvature_m_inv: result.curvatureMInv,
    tracking_phase: result.trackingPhase,
    close_approach_active: result.closeApproachActive,
    distance_hold_error_m: result.distanceHoldErrorM,
    distance_hold_active: result.distanceHoldActive,
    distance_recovery_active: result.distanceRecoveryActive,
    desired_forward_mps: result.desiredForwardSpeedMps,
    commanded_forward_mps: result.commandedForwardSpeedMps ?? result.forwardSpeedMps,
    throttle_percent: result.throttlePercent ?? command.throttle,
    steering_deg: result.steeringDegrees ?? command.steering,
    command_left_pwm: command.leftPwm,
    command_right_pwm: command.rightPwm,
    actual_left_pwm: actualOutputs[`ch${ROVER_LEFT_CHANNEL}`],
    actual_right_pwm: actualOutputs[`ch${ROVER_RIGHT_CHANNEL}`],
    output_neutral_verified: result.outputNeutralVerified
  };
}

function startUwbTestLog(result) {
  try {
    const session = uwbTestLogger.start(buildUwbTestSample(result, 'start'));
    addLog('UWB_LOG', `Test log started: ${session.fileName}`);
    return session;
  } catch (error) {
    addLog('ERROR', `Failed to start UWB test log: ${error.message}`);
    return null;
  }
}

function recordUwbTestSample(result = uwbFollowState, event = 'sample') {
  try {
    uwbTestLogger.record(buildUwbTestSample(result, event));
  } catch (error) {
    addLog('ERROR', `Failed to write UWB test log: ${error.message}`);
  }
}

function finishUwbTestLog(reason = 'stopped', result = uwbFollowState) {
  try {
    const session = uwbTestLogger.stop(buildUwbTestSample(result, 'stop', reason));
    if (session) addLog('UWB_LOG', `Test log saved: ${session.fileName}`);
    return session;
  } catch (error) {
    addLog('ERROR', `Failed to finish UWB test log: ${error.message}`);
    return null;
  }
}

function resetUwbHoldTransition() {
  uwbHoldingEnteredAt = 0;
  uwbHoldingManualConfirmedAt = 0;
  uwbHoldingModeRequestedAt = 0;
  uwbResumeStartedAt = 0;
  uwbResumeModeRequestedAt = 0;
}

function stopUwbFollow(reason = 'manual_stop', { disarm = false } = {}) {
  lastUwbPointApproach.reset();
  uwbAutoResume.cancel();
  uwbGpsDriftHold.reset();
  const wasRunning = uwbFollowState.active || uwbFollowTransitionBusy;
  const stoppedControlMode = uwbFollowControlMode;
  intermittentUwbFollow.reset();
  uwbFollowTransitionId += 1;
  uwbFollowTransitionBusy = false;
  uwbFollowController.reset();
  resetUwbHoldTransition();
  sendUwbFollowStop(reason);
  if (disarm) disarmAndReturnManual(reason);
  publishUwbFollowState({
    safe: false,
    reason,
    trackingMethod: uwbTrackingMethod,
    controlMode: stoppedControlMode,
    requiredFlightMode: stoppedControlMode === 'guided_velocity' ? 'GUIDED' : stoppedControlMode === 'relative_manual' ? 'MANUAL' : stoppedControlMode === 'relative_acro' ? 'ACRO' : null,
    navigationAvailable: false,
    commandFrame: stoppedControlMode === 'guided_velocity' ? 'BODY_NED' : 'BODY_RELATIVE',
    relativeBodyM: { x: 0, y: 0 },
    forwardSpeedMps: 0,
    yawRateDegS: 0,
    yawRateRadS: 0,
    throttlePercent: 0,
    steeringDegrees: 0,
    velocityNed: { x: 0, y: 0 },
    desiredSpeedMps: 0
  }, false);
  finishUwbTestLog(reason, uwbFollowState);
  uwbFollowControlMode = 'auto';
  if (wasRunning) addLog('UWB_FOLLOW', `Stopped: ${reason}${disarm ? ' and disarmed' : ''}`);
}

function selectUwbTrackingMethod(requestedMethod) {
  const method = String(requestedMethod || '').trim().toLowerCase();
  if (!['traditional', 'neural'].includes(method)) {
    return { ok: false, error: 'tracking_method_must_be_traditional_or_neural' };
  }
  if (method === 'neural' && uwbFollowMode !== 'rear') {
    return { ok: false, error: 'side_follow_requires_traditional' };
  }
  if (method === 'neural' && !neuralUwbFollowController) {
    return { ok: false, error: `neural_policy_unavailable:${neuralUwbFollowLoadError || 'load_failed'}` };
  }
  if (uwbFollowState.active || uwbFollowTransitionBusy || uwbAutoResume.pending) {
    return { ok: false, error: 'stop_tracking_before_switching_method' };
  }
  intermittentUwbFollow.reset();
  lastUwbPointApproach.reset();
  sendUwbFollowStop('tracking_method_switch');
  uwbAutoResume.cancel();
  traditionalUwbFollowController.reset();
  if (neuralUwbFollowController) neuralUwbFollowController.reset();
  uwbTrackingMethod = method;
  uwbFollowController = uwbFollowMode !== 'rear' ? sideUwbFollowController
    : method === 'neural' ? neuralUwbFollowController : traditionalUwbFollowController;
  publishUwbFollowState(idleUwbFollowResult('method_selected'), false);
  addLog('UWB_FOLLOW', `Tracking method selected: ${method}`);
  return { ok: true, method };
}

function selectUwbFollowMode(requestedMode, distanceM, angleDeg, angleToleranceDeg) {
  if (!FOLLOW_MODES.includes(requestedMode)) return { ok: false, error: 'follow_mode_must_be_rear_left_or_right' };
  if (uwbFollowState.active || uwbFollowTransitionBusy || uwbAutoResume.pending)
    return { ok: false, error: 'stop_tracking_before_switching_mode' };
  const distance = distanceM === undefined ? sideUwbFollowController.options.distance_m : distanceM;
  try { sideUwbFollowController.setMode(requestedMode === 'rear' ? 'left' : requestedMode, distance, angleDeg, angleToleranceDeg); }
  catch (error) { return { ok: false, error: error.message }; }
  // Selecting a position never starts propulsion or changes flight mode.
  sendUwbFollowStop('follow_mode_switch');
  intermittentUwbFollow.reset();
  lastUwbPointApproach.reset();
  uwbGpsDriftHold.reset();
  traditionalUwbFollowController.reset();
  neuralUwbFollowController?.reset();
  uwbFollowMode = requestedMode;
  if (uwbFollowMode !== 'rear') uwbTrackingMethod = 'traditional';
  uwbFollowController = uwbFollowMode !== 'rear' ? sideUwbFollowController
    : uwbTrackingMethod === 'neural' ? neuralUwbFollowController : traditionalUwbFollowController;
  publishUwbFollowState({ ...idleUwbFollowResult('mode_selected'), ...sideUwbFollowController.referenceSettings(),
    desiredBearingDeg: requestedMode === 'rear' ? 0 : sideUwbFollowController.referenceSettings().desiredBearingDeg }, false);
  addLog('UWB_FOLLOW', `Follow position selected: ${uwbFollowMode}, side distance ${distance}m`);
  return { ok: true };
}

function requireUwbFollowStartClearance(controlMode = uwbFollowControlMode) {
  if (UWB_USB_ENABLED && config.uwb_usb.vessel_control_enabled !== true) {
    return { safe: false, reason: 'usb_uwb_gimbal_only', controlMode };
  }
  const now = Date.now();
  return uwbFollowController.preflight({
    now,
    telemetry: sharedUwbControlTelemetry(now, true),
    connected: systemState.isConnected,
    controlMode
  });
}

async function waitForFollowTelemetry(description, predicate, transitionId, { timeoutMs = 5000, guardSensors = true, resumeDeadline = null } = {}) {
  const deadline = resumeDeadline ?? (Date.now() + timeoutMs);
  while (Date.now() < deadline) {
    if (transitionId !== uwbFollowTransitionId) throw new Error('start_cancelled');
    if (guardSensors) {
      const preflight = requireUwbFollowStartClearance();
      if (resumeDeadline !== null) {
        const failure = uwbAutoResume.transitionFailure(Date.now(), sharedUwbControlTelemetry(Date.now()), preflight);
        if (failure) throw new Error(failure);
        sendUwbFollowStop('auto_resume_waiting_fresh_measurement');
        if (!preflight.safe) {
          await new Promise((resolve) => setTimeout(resolve, 100));
          continue;
        }
      } else if (!preflight.safe) throw new Error(preflight.reason);
    }
    if (predicate(systemState.telemetry)) return;
    await new Promise((resolve) => setTimeout(resolve, 100));
  }
  if (resumeDeadline !== null && requireUwbFollowStartClearance().reason === 'uwb_stale') {
    throw new Error('auto_resume_signal_timeout');
  }
  throw new Error(`${description}_timeout`);
}

function sendUwbRelativeDrive(result) {
  if(result.relativeImuControl) {
    const governed=intermittentUwbFollow.governDrive({throttle:result.throttlePercent||0,steering:result.steeringDegrees||0},result);
    // Limit the FINAL normalized command, after prediction/startup/braking
    // caps. Independent yaw slew must never overpower the current surge and
    // turn one propeller backwards. Reuse the traditional motor turn share.
    const requested=normalizeRoverControl(governed);
    const throttle=Math.max(0,requested.throttle);
    const throttleSpan=Math.max(Math.abs(ROVER_THROTTLE_MIN),Math.abs(ROVER_THROTTLE_MAX),1);
    const steeringSpan=Math.max(Math.abs(ROVER_STEERING_MIN),Math.abs(ROVER_STEERING_MAX),1);
    const sameDirectionSteeringLimit=throttle*steeringSpan/throttleSpan
      *traditionalManualPropulsion.limiter.config.steeringShare;
    const steering=clamp(requested.steering,-sameDirectionSteeringLimit,sameDirectionSteeringLimit);
    const limited=result.rawControl||result.followMode?traditionalManualPropulsion.update({
      now:Date.now(),result:{...result,throttlePercent:throttle,steeringDegrees:steering},
      telemetry:systemState.telemetry,connected:systemState.isConnected
    }):{throttle,steering,safe:true};
    if(!limited.safe){forceNeutralRoverControl('UWB_IMU_RELATIVE',limited.reason);return limited;}
    const output=sendManualRoverOutput(limited,'UWB_IMU_RELATIVE');
    uwbFollowController.relativeImuControl?.trackApplied?.(output.throttle,output.steering);
    uwbFollowController.trackApplied?.(output.throttle, output.steering);
    lastRoverCommandAt=Date.now();
    Object.assign(result,{throttlePercent:output.throttle,steeringDegrees:output.steering});
    return {...output,safe:true,sameDirectionSteeringLimit,
      sameDirectionLimited:Math.abs(requested.steering)>sameDirectionSteeringLimit+1e-9,
      propulsion:result.planner==='nmpc'?'optional_gps_relative_nmpc':result.gpsSpeedControlActive?'uwb_gps_speed':'relative_rate_throttle',absoluteSpeedObservable:result.gpsSpeedControlActive===true};
  }
  if (result.controlMode === 'relative_acro') {
    const command = intermittentUwbFollow.governAcro({ ...result,
      pausePropulsion: result.pausePropulsion || result.reason === 'holding_distance' },
      Math.min(2, result.speedLimitMps || 2), uwbFollowController.config.maxYawRateDegS,
      uwbFollowController.config.relativeSteeringLimitDeg, uwbFollowController.config.relativeThrottleLimitPercent);
    sendMavlinkCommand('ROVER_ACRO', command);
    Object.assign(result, command, { commandedForwardSpeedMps: command.forwardSpeedMps,
      yawRateRadS: command.yawRateDegS * Math.PI / 180 });
    lastRoverCommandAt = Date.now();
    return { safe: true, throttle: result.throttlePercent || 0, steering: result.steeringDegrees || 0,
      ...command, propulsion: 'acro_velocity', sameDirectionLimited: false, sameDirectionSteeringLimit: null };
  }
  if (result.trackingMethod === 'neural') {
    const output = neuralManualPropulsion.update({
      now: Date.now(), result, telemetry: systemState.telemetry, connected: systemState.isConnected
    });
    if (!output.safe) {
      forceNeutralRoverControl('UWB_NEURAL', output.reason);
      return output;
    }
    const normalized = sendManualRoverOutput(intermittentUwbFollow.governDrive(output, result), 'UWB_NEURAL');
    lastRoverCommandAt = Date.now();
    return { ...normalized, safe: true, propulsion: 'dual_thrust', sameDirectionLimited: false,
      sameDirectionSteeringLimit: Math.abs(normalized.throttle) * neuralManualPropulsion.limiter.steeringSpan / neuralManualPropulsion.limiter.throttleSpan };
  }
  if (result.controlMode === 'relative_manual') {
    const output = traditionalManualPropulsion.update({
      now: Date.now(), result, telemetry: systemState.telemetry, connected: systemState.isConnected
    });
    if (!output.safe) {
      forceNeutralRoverControl('UWB_TRADITIONAL', output.reason);
      return output;
    }
    const normalized = sendManualRoverOutput(intermittentUwbFollow.governDrive(output, result), 'UWB_TRADITIONAL');
    lastRoverCommandAt = Date.now();
    return { ...normalized, safe: true, propulsion: 'dual_motor',
      sameDirectionSteeringLimit: Math.abs(normalized.throttle) * traditionalManualPropulsion.limiter.steeringSpan / traditionalManualPropulsion.limiter.throttleSpan * traditionalManualPropulsion.limiter.config.steeringShare,
      sameDirectionLimited: false };
  }
  const requested = normalizeRoverControl({
    throttle: result.throttlePercent,
    steering: result.steeringDegrees
  });
  const throttleSpan = Math.max(Math.abs(ROVER_THROTTLE_MIN), Math.abs(ROVER_THROTTLE_MAX), 1);
  const steeringSpan = Math.max(Math.abs(ROVER_STEERING_MIN), Math.abs(ROVER_STEERING_MAX), 1);
  const sameDirectionSteeringLimit = Math.abs(requested.throttle) * steeringSpan / throttleSpan;
  const normalized = normalizeRoverControl({
    throttle: requested.throttle,
    steering: clamp(requested.steering, -sameDirectionSteeringLimit, sameDirectionSteeringLimit)
  });
  sendMavlinkCommand('ROVER_DRIVE', {
    throttle: normalized.throttle,
    steering: normalized.steering,
    protocol: ROVER_CONTROL_PROTOCOL,
    reason: 'uwb_relative_follow'
  });
  lastRoverCommandAt = Date.now();
  systemState.roverControl = {
    throttle: normalized.throttle,
    steering: normalized.steering,
    leftPwm: normalized.leftPwm,
    rightPwm: normalized.rightPwm
  };
  systemState.motorStatus[`ch${ROVER_LEFT_CHANNEL}`] = normalized.leftPwm;
  systemState.motorStatus[`ch${ROVER_RIGHT_CHANNEL}`] = normalized.rightPwm;
  emitDashboardState('rover_control_update', {
    ...systemState.roverControl,
    source: 'UWB_RELATIVE',
    timestamp: new Date().toISOString()
  });
  return {
    ...normalized,
    sameDirectionSteeringLimit,
    sameDirectionLimited: Math.abs(requested.steering) > sameDirectionSteeringLimit + 1e-9
  };
}

function holdOutputsAreNeutral() {
  const outputs = systemState.telemetry.servoOutputs || {};
  const left = Number(outputs[`ch${ROVER_LEFT_CHANNEL}`]);
  const right = Number(outputs[`ch${ROVER_RIGHT_CHANNEL}`]);
  return Number.isFinite(left)
    && Number.isFinite(right)
    && left > 0
    && right > 0
    && Math.abs(left - PWM_CENTER) <= UWB_HOLD_PWM_TOLERANCE
    && Math.abs(right - PWM_CENTER) <= UWB_HOLD_PWM_TOLERANCE;
}

function maintainUwbHoldingMode(result) {
  const now = Date.now();
  const flightMode = String(systemState.telemetry.flightMode || '').toUpperCase();
  if (result.controlMode === 'relative_acro') {
    const hold=uwbGpsDriftHold.update(now,systemState.telemetry,result);
    sendMavlinkCommand('ROVER_ACRO', { forwardSpeedMps: hold.forwardSpeedMps, yawRateDegS: hold.yawRateDegS });
    result.gpsDriftHold=hold;
    result.forwardSpeedMps=hold.forwardSpeedMps;result.yawRateDegS=hold.yawRateDegS;
    result.yawRateRadS=hold.yawRateDegS*Math.PI/180;
    lastRoverCommandAt = now;
    result.holdFlightMode = 'ACRO';
    result.outputNeutralVerified = holdOutputsAreNeutral();
    return true;
  }
  if (uwbHoldingEnteredAt === 0) {
    uwbHoldingEnteredAt = now;
    uwbHoldingManualConfirmedAt = 0;
    uwbHoldingModeRequestedAt = 0;
    uwbResumeStartedAt = 0;
    uwbResumeModeRequestedAt = 0;
  }

  if (flightMode !== 'MANUAL' && now - uwbHoldingModeRequestedAt >= UWB_HOLD_MODE_RETRY_MS) {
    sendMavlinkCommand('SET_MODE', { mode: 'MANUAL', reason: 'uwb_holding_distance' });
    uwbHoldingModeRequestedAt = now;
  }
  if (flightMode === 'MANUAL' && uwbHoldingManualConfirmedAt === 0) {
    uwbHoldingManualConfirmedAt = now;
  }

  const outputNeutralVerified = holdOutputsAreNeutral();
  result.holdFlightMode = 'MANUAL';
  result.outputNeutralVerified = outputNeutralVerified;
  result.leftPwm = Number(systemState.telemetry.servoOutputs?.[`ch${ROVER_LEFT_CHANNEL}`]) || null;
  result.rightPwm = Number(systemState.telemetry.servoOutputs?.[`ch${ROVER_RIGHT_CHANNEL}`]) || null;

  const neutralTimedOut = systemState.telemetry.armed === true
    && flightMode === 'MANUAL'
    && uwbHoldingManualConfirmedAt > 0
    && now - uwbHoldingManualConfirmedAt > UWB_HOLD_NEUTRAL_TIMEOUT_MS
    && !outputNeutralVerified;
  if (neutralTimedOut) {
    addLog('SAFETY', 'Holding output failed to return to 1500/1500; emergency disarm executed');
    sendMavlinkCommand('EMERGENCY_STOP', { reason: 'holding_output_not_neutral' });
    stopUwbFollow('holding_output_not_neutral', { disarm: true });
    return false;
  }
  return true;
}

function maintainUwbResumeTransition(result) {
  const now = Date.now();
  const requiredFlightMode = result.requiredFlightMode
    || (uwbFollowControlMode === 'relative_manual' ? 'MANUAL' : uwbFollowControlMode === 'guided_velocity' ? 'GUIDED' : 'ACRO');
  if (uwbResumeStartedAt === 0) {
    uwbResumeStartedAt = now;
    uwbResumeModeRequestedAt = 0;
    uwbFollowController.reset();
    addLog('UWB_FOLLOW', `Target left holding zone; restoring ${requiredFlightMode} before propulsion resumes`);
  }

  sendUwbFollowStop('resume_mode_transition');
  if (now - uwbResumeModeRequestedAt >= UWB_HOLD_MODE_RETRY_MS) {
    sendMavlinkCommand('SET_MODE', { mode: requiredFlightMode, reason: 'uwb_resume_tracking' });
    uwbResumeModeRequestedAt = now;
  }

  if (now - uwbResumeStartedAt > UWB_RESUME_MODE_TIMEOUT_MS) {
    addLog('SAFETY', `UWB follow could not restore ${requiredFlightMode}; stopping and disarming`);
    stopUwbFollow('resume_mode_timeout', { disarm: true });
    return;
  }

  publishUwbFollowState({
    ...uwbFollowState,
    safe: true,
    status: 'resuming',
    reason: 'resume_mode_transition',
    requiredFlightMode,
    forwardSpeedMps: 0,
    yawRateDegS: 0,
    yawRateRadS: 0,
    throttlePercent: 0,
    steeringDegrees: 0,
    velocityNed: { x: 0, y: 0 },
    desiredSpeedMps: 0,
    leftPwm: PWM_CENTER,
    rightPwm: PWM_CENTER
  }, true);
  recordUwbTestSample(uwbFollowState, 'resuming');
}

function maintainUwbAutoResume() {
  const now = Date.now();
  const telemetry = sharedUwbControlTelemetry(now);
  const preflight = requireUwbFollowStartClearance('auto');
  const ready = uwbAutoResume.observe(now, telemetry, preflight);
  publishUwbFollowState({ ...idleUwbFollowResult(ready ? 'auto_resume_ready' : 'awaiting_trusted_uwb'),
    status: 'awaiting_signal', waitingReason: preflight.safe ? null : preflight.reason,
    lastStopReason: uwbAutoResume.lastStopReason }, false);
  if (!ready || !uwbAutoResume.beginAttempt()) return;
  addLog('UWB_FOLLOW', 'Trusted UWB recovered; automatically restoring mode and arming');
  const response = { status() { return this; }, json(value) { return value; } };
  Promise.resolve(startUwbFollowRequest({ body: {}, uwbAutoResume: true }, response)).catch((error) => {
    stopUwbFollow('auto_resume_internal_error', { disarm: true });
    addLog('SAFETY', `Automatic UWB resume failed: ${error.message}`);
  });
}

function updateUwbFollow() {
  if (!uwbFollowState.active) {
    if (!uwbFollowTransitionBusy) {
      if (uwbAutoResume.pending) { maintainUwbAutoResume(); return; }
      const preflight = requireUwbFollowStartClearance('auto');
      const reason = preflight.safe ? 'method_selected' : preflight.reason;
      if (uwbFollowState.reason !== reason) {
        publishUwbFollowState(
          preflight.safe
            ? { ...idleUwbFollowResult('method_selected'), controlMode: preflight.controlMode, navigationAvailable: preflight.navigationAvailable }
            : preflight,
          false
        );
      }
    }
    return;
  }

  const now = Date.now();
  const controlTelemetry = sharedUwbControlTelemetry(now, true);
  const followInput = {
    controller: uwbFollowController,
    now,
    telemetry: controlTelemetry,
    connected: systemState.isConnected,
    controlMode: uwbFollowControlMode
  };
  // The side controller keeps its own qualified target history through gaps.
  let result;
  if (controlTelemetry.guidanceSource === 'unavailable' && !uwbFollowController.followMode) {
    // Visual bearing alone has no range. Do not enter rear prediction, last-point
    // approach, or GPS drift guidance. The existing mode/arm/link checks still apply.
    const reason = controlTelemetry.uwb.rejectionReason === 'target_identity_changed' ? 'target_identity_changed' : 'uwb_stale';
    const stale = { safe: false, reason, controlMode: uwbFollowControlMode };
    result = holdForMissingUwb({ ...followInput, enabled: true, result: stale, imuTimeoutMs: uwbFollowController.config.navigationTimeoutMs });
    lastUwbPointApproach.reset();
  } else {
    result = !uwbFollowController.followMode ? intermittentUwbFollow.update(followInput)
      : uwbFollowController.update(followInput);
    result = lastUwbPointApproach.update({ enabled: UWB_HOLD_ON_POSITION_LOSS && !uwbFollowController.followMode, result,
      telemetry: controlTelemetry, connected: systemState.isConnected, now,
      controlMode: uwbFollowControlMode, imuTimeoutMs: uwbFollowController.config.navigationTimeoutMs,
      appliedCommand: systemState.roverControl, calibration: uwbFollowController.config });
  }
  if (controlTelemetry.guidanceSource) {
    result.followSource = 'uwb+vision';
    result.guidanceSource = controlTelemetry.guidanceSource;
    result.fusionReason = controlTelemetry.fusionReason;
  }
  if (result.positionWaiting && !uwbFollowState.positionWaiting) {
    if (!uwbFollowController.followMode) uwbFollowController.reset({ preserveRearCoast: true });
    intermittentUwbFollow.reset();
    addLog('UWB_FOLLOW', 'UWB position unavailable; maintaining neutral output in the current armed session');
  } else if (!result.positionWaiting && uwbFollowState.positionWaiting && result.safe) {
    addLog('UWB_FOLLOW', 'UWB position recovered; continuing the current armed session');
  }
  if (result.lastPointApproach?.active && !uwbFollowState.lastPointApproach?.active) {
    uwbFollowController.reset();
    addLog('UWB_FOLLOW', 'UWB lost; bounded model approach to the frozen last position (estimated displacement)');
  }
  if (result.safe && !result.pausePropulsion) result = uwbAutoResume.ramp(result, now);
  const previousReason = uwbFollowState.reason;
  const previousStatus = uwbFollowState.status;
  if (!result.safe) {
    const waitingToResume = uwbFollowControlMode !== 'relative_acro' && (previousStatus === 'holding' || previousStatus === 'resuming');
    const expectedModeTransition = result.reason === 'manual_required' || result.reason === 'acro_required' || result.reason === 'guided_required';
    if (waitingToResume && expectedModeTransition) {
      maintainUwbResumeTransition(result);
      return;
    }
    sendUwbFollowStop(result.reason);
    disarmAndReturnManual(result.reason);
    lastUwbPointApproach.reset();
    uwbFollowTransitionId += 1;
    uwbFollowTransitionBusy = false;
    uwbAutoResume.stopped(result.reason);
    uwbGpsDriftHold.reset();
    publishUwbFollowState(result, false);
    finishUwbTestLog(result.reason, result);
    intermittentUwbFollow.reset();
    if (previousReason !== result.reason) addLog('SAFETY', `UWB follow stopped: ${result.reason}`);
    uwbFollowController.reset();
    uwbFollowControlMode = 'auto';
    return;
  }

  if (result.pausePropulsion) {
    if (result.relativeImuControl) {
      const drive = sendUwbRelativeDrive({ ...result, throttlePercent: 0, steeringDegrees: 0 });
      if (drive.safe === false) { stopUwbFollow(drive.reason, { disarm: true }); return; }
    } else if (result.controlMode !== 'relative_acro') sendUwbFollowStop(result.reason);
    if (!maintainUwbHoldingMode(result)) return;
    publishUwbFollowState(result, true);
    recordUwbTestSample(result, 'waiting_target');
    return;
  }
  uwbGpsDriftHold.track(now,systemState.telemetry,result);

  if (result.reason === 'holding_distance') {
    if (result.controlMode === 'relative_acro' || result.controlMode === 'relative_manual') {
      const drive = sendUwbRelativeDrive(result);
      if (drive.safe === false) { stopUwbFollow(drive.reason, { disarm: true }); return; }
      result.throttlePercent = drive.throttle;
      result.steeringDegrees = drive.steering;
      result.sameDirectionSteeringLimitDeg = drive.sameDirectionSteeringLimit;
      result.sameDirectionLimited = drive.sameDirectionLimited;
    } else {
      sendMavlinkCommand('ROVER_BODY_VELOCITY', {
        forwardSpeedMps: 0,
        yawRateRadS: 0,
        speedLimitMps: result.speedLimitMps
      });
      forceNeutralRoverControl('UWB_HOLD', 'holding_distance');
    }
    if (!maintainUwbHoldingMode(result)) return;
    publishUwbFollowState(result, true);
    recordUwbTestSample(result, 'holding');
    if (previousReason !== result.reason) {
      addLog('UWB_FOLLOW', `Target within ${result.holdingDistanceM.toFixed(2)}m; switching to MANUAL until outputs verify 1500/1500`);
    }
    return;
  }

  if (uwbHoldingEnteredAt > 0 || uwbResumeStartedAt > 0) resetUwbHoldTransition();
  if (result.controlMode === 'relative_acro' || result.controlMode === 'relative_manual') {
    const drive = sendUwbRelativeDrive(result);
    if (drive.safe === false) { stopUwbFollow(drive.reason, { disarm: true }); return; }
    result.throttlePercent = drive.throttle;
    result.steeringDegrees = drive.steering;
    result.leftPwm = drive.leftPwm;
    result.rightPwm = drive.rightPwm;
    result.sameDirectionSteeringLimitDeg = drive.sameDirectionSteeringLimit;
    result.sameDirectionLimited = drive.sameDirectionLimited;
  } else {
    sendMavlinkCommand('ROVER_BODY_VELOCITY', {
      forwardSpeedMps: result.forwardSpeedMps,
      yawRateRadS: result.yawRateRadS,
      speedLimitMps: result.speedLimitMps
    });
  }
  publishUwbFollowState(result, true);
  recordUwbTestSample(result, 'sample');
  if (previousReason !== result.reason) {
    addLog('UWB_FOLLOW', result.relativeImuControl
      ? `Relative UWB/IMU tracking; throttle ${Number(result.throttlePercent||0).toFixed(1)}%`
      : `Tracking started at limit ${result.speedLimitMps.toFixed(2)}m/s`);
  }
}

function mergeUwbTelemetry(_previous, incomingUwb) {
  return {...smoothedUwbOutput.view(incomingUwb, Date.now()),coordinateCalibration:{
    bearingSign:traditionalUwbFollowController.config.bearingSign,
    bearingScale:traditionalUwbFollowController.config.bearingScale,
    bearingOffsetDeg:traditionalUwbFollowController.config.bearingOffsetDeg}};
}

function updateTelemetry(newTelemetry = {}) {
  if (!newTelemetry || typeof newTelemetry !== 'object') {
    return;
  }
  let motorOutputsUpdated = false;

  const previous = systemState.telemetry;
  const nextTelemetry = {
    position: { ...previous.position },
    attitude: { ...previous.attitude },
    velocity: { ...previous.velocity },
    ekf: { ...(previous.ekf || {}) },
    battery: { ...previous.battery },
    servoOutputs: { ...(previous.servoOutputs || {}) },
    temperature: { ...previous.temperature },
    gps: { ...previous.gps },
    uwb: { ...(previous.uwb || {}) },
    uwbPath: previous.uwbPath || null,
    imuCalibration: { ...(previous.imuCalibration || createDefaultImuCalibrationState()) },
    flightMode: previous.flightMode,
    pilotSteering: newTelemetry.pilotSteering || previous.pilotSteering,
    acroControl: newTelemetry.acroControl || previous.acroControl,
    systemStatus: previous.systemStatus,
    armed: previous.armed
  };

  if (newTelemetry.position) {
    nextTelemetry.position.lat = asFiniteNumber(newTelemetry.position.lat, nextTelemetry.position.lat);
    nextTelemetry.position.lon = asFiniteNumber(newTelemetry.position.lon, nextTelemetry.position.lon);
    nextTelemetry.position.alt = asFiniteNumber(newTelemetry.position.alt, nextTelemetry.position.alt);
    if (typeof newTelemetry.position.source === 'string') {
      nextTelemetry.position.source = newTelemetry.position.source;
    }
    nextTelemetry.position.updatedAt = mergeNullableFiniteNumber(
      newTelemetry.position,
      'updatedAt',
      nextTelemetry.position.updatedAt
    );
  }

  if (newTelemetry.attitude) {
    nextTelemetry.attitude.updatedAt = mergeNullableFiniteNumber(newTelemetry.attitude, 'updatedAt', nextTelemetry.attitude.updatedAt);
    nextTelemetry.attitude.roll = asFiniteNumber(newTelemetry.attitude.roll, nextTelemetry.attitude.roll);
    nextTelemetry.attitude.pitch = asFiniteNumber(newTelemetry.attitude.pitch, nextTelemetry.attitude.pitch);
    nextTelemetry.attitude.yaw = asFiniteNumber(newTelemetry.attitude.yaw, nextTelemetry.attitude.yaw);
    nextTelemetry.attitude.yawRateDegS = asFiniteNumber(
      newTelemetry.attitude.yawRateDegS,
      nextTelemetry.attitude.yawRateDegS
    );
  }

  if (newTelemetry.velocity) {
    // The bridge's velocity vector and position share GLOBAL_POSITION_INT.
    // Preserve that observation clock even when cached telemetry is republished.
    if(Number.isFinite(newTelemetry.velocity.vx)&&Number.isFinite(newTelemetry.velocity.vy))
      nextTelemetry.velocity.updatedAt=Number.isFinite(newTelemetry.velocity.updatedAt)?newTelemetry.velocity.updatedAt
        :newTelemetry.position?.source==='GLOBAL_POSITION_INT'&&Number.isFinite(newTelemetry.position.updatedAt)?newTelemetry.position.updatedAt:null;
    nextTelemetry.velocity.vx = asFiniteNumber(newTelemetry.velocity.vx, nextTelemetry.velocity.vx);
    nextTelemetry.velocity.vy = asFiniteNumber(newTelemetry.velocity.vy, nextTelemetry.velocity.vy);
    nextTelemetry.velocity.vz = asFiniteNumber(newTelemetry.velocity.vz, nextTelemetry.velocity.vz);
  }

  if (newTelemetry.ekf && typeof newTelemetry.ekf === 'object') {
    nextTelemetry.ekf.healthy = newTelemetry.ekf.healthy === true;
    nextTelemetry.ekf.flags = asFiniteNumber(newTelemetry.ekf.flags, nextTelemetry.ekf.flags || 0);
    nextTelemetry.ekf.velocityVariance = mergeNullableFiniteNumber(newTelemetry.ekf, 'velocityVariance', nextTelemetry.ekf.velocityVariance);
    nextTelemetry.ekf.positionHorizontalVariance = mergeNullableFiniteNumber(newTelemetry.ekf, 'positionHorizontalVariance', nextTelemetry.ekf.positionHorizontalVariance);
    nextTelemetry.ekf.compassVariance = mergeNullableFiniteNumber(newTelemetry.ekf, 'compassVariance', nextTelemetry.ekf.compassVariance);
    nextTelemetry.ekf.updatedAt = mergeNullableFiniteNumber(newTelemetry.ekf, 'updatedAt', nextTelemetry.ekf.updatedAt);
    if (typeof newTelemetry.ekf.source === 'string') nextTelemetry.ekf.source = newTelemetry.ekf.source;
  }

  if (newTelemetry.battery) {
    nextTelemetry.battery.voltage = asFiniteNumber(newTelemetry.battery.voltage, nextTelemetry.battery.voltage);
    nextTelemetry.battery.current = asFiniteNumber(newTelemetry.battery.current, nextTelemetry.battery.current);
    nextTelemetry.battery.percentage = asFiniteNumber(newTelemetry.battery.percentage, nextTelemetry.battery.percentage);
  }

  if (newTelemetry.servoOutputs && typeof newTelemetry.servoOutputs === 'object') {
    for (const [channel, pwm] of Object.entries(newTelemetry.servoOutputs)) {
      const normalizedPwm = asFiniteNumber(pwm, 0);
      nextTelemetry.servoOutputs[channel] = normalizedPwm;
      if (/^ch[1-8]$/i.test(channel) && normalizedPwm > 0) {
        systemState.motorStatus[channel.toLowerCase()] = normalizedPwm;
        motorOutputsUpdated = true;
      }
    }
  }

  if (newTelemetry.temperature) {
    nextTelemetry.temperature.hostBoard = mergeOptionalFiniteNumber(newTelemetry.temperature.hostBoard, nextTelemetry.temperature.hostBoard);
    nextTelemetry.temperature.flightController = mergeOptionalFiniteNumber(newTelemetry.temperature.flightController, nextTelemetry.temperature.flightController);
    nextTelemetry.temperature.motorLeft = mergeOptionalFiniteNumber(newTelemetry.temperature.motorLeft, nextTelemetry.temperature.motorLeft);
    nextTelemetry.temperature.motorRight = mergeOptionalFiniteNumber(newTelemetry.temperature.motorRight, nextTelemetry.temperature.motorRight);
  }

  if (newTelemetry.gps) {
    nextTelemetry.gps.satellites = asFiniteNumber(newTelemetry.gps.satellites, nextTelemetry.gps.satellites);
    nextTelemetry.gps.hdop = asFiniteNumber(newTelemetry.gps.hdop, nextTelemetry.gps.hdop);
    nextTelemetry.gps.fixType = asFiniteNumber(newTelemetry.gps.fixType, nextTelemetry.gps.fixType);
    nextTelemetry.gps.latitude = asFiniteNumber(newTelemetry.gps.latitude, nextTelemetry.gps.latitude);
    nextTelemetry.gps.longitude = asFiniteNumber(newTelemetry.gps.longitude, nextTelemetry.gps.longitude);
    nextTelemetry.gps.altitude = asFiniteNumber(newTelemetry.gps.altitude, nextTelemetry.gps.altitude);
    nextTelemetry.gps.horizontalAccuracy = mergeNullableFiniteNumber(
      newTelemetry.gps,
      'horizontalAccuracy',
      nextTelemetry.gps.horizontalAccuracy
    );
    nextTelemetry.gps.verticalAccuracy = mergeNullableFiniteNumber(
      newTelemetry.gps,
      'verticalAccuracy',
      nextTelemetry.gps.verticalAccuracy
    );
    nextTelemetry.gps.groundSpeed = mergeNullableFiniteNumber(
      newTelemetry.gps,
      'groundSpeed',
      nextTelemetry.gps.groundSpeed
    );
    nextTelemetry.gps.course = mergeNullableFiniteNumber(newTelemetry.gps, 'course', nextTelemetry.gps.course);
    nextTelemetry.gps.updatedAt = mergeNullableFiniteNumber(newTelemetry.gps, 'updatedAt', nextTelemetry.gps.updatedAt);
  }

  if (!UWB_USB_ENABLED && newTelemetry.uwb && typeof newTelemetry.uwb === 'object') {
    nextTelemetry.uwb = mergeUwbTelemetry(nextTelemetry.uwb, newTelemetry.uwb);
  }

  if (newTelemetry.imuCalibration && typeof newTelemetry.imuCalibration === 'object') {
    const incomingCalibration = newTelemetry.imuCalibration;

    if (typeof incomingCalibration.active === 'boolean') {
      nextTelemetry.imuCalibration.active = incomingCalibration.active;
    }

    if (typeof incomingCalibration.mode === 'string' && incomingCalibration.mode.trim()) {
      nextTelemetry.imuCalibration.mode = incomingCalibration.mode.trim().toUpperCase();
    }

    if (typeof incomingCalibration.status === 'string' && incomingCalibration.status.trim()) {
      nextTelemetry.imuCalibration.status = incomingCalibration.status.trim().toUpperCase();
    }

    if (typeof incomingCalibration.step === 'string') {
      nextTelemetry.imuCalibration.step = incomingCalibration.step.trim().toUpperCase();
    }

    if (Object.prototype.hasOwnProperty.call(incomingCalibration, 'stepCode')) {
      if (incomingCalibration.stepCode === null || incomingCalibration.stepCode === '') {
        nextTelemetry.imuCalibration.stepCode = null;
      } else {
        const stepCode = Number.parseInt(String(incomingCalibration.stepCode), 10);
        nextTelemetry.imuCalibration.stepCode = Number.isFinite(stepCode) ? stepCode : nextTelemetry.imuCalibration.stepCode;
      }
    }

    if (typeof incomingCalibration.instructions === 'string') {
      nextTelemetry.imuCalibration.instructions = incomingCalibration.instructions.trim();
    }

    if (Object.prototype.hasOwnProperty.call(incomingCalibration, 'progress')) {
      if (incomingCalibration.progress === null || incomingCalibration.progress === '') {
        nextTelemetry.imuCalibration.progress = null;
      } else {
        nextTelemetry.imuCalibration.progress = asFiniteNumber(
          incomingCalibration.progress,
          nextTelemetry.imuCalibration.progress ?? 0
        );
      }
    }

    if (Object.prototype.hasOwnProperty.call(incomingCalibration, 'lastAckCommand')) {
      if (incomingCalibration.lastAckCommand === null || incomingCalibration.lastAckCommand === '') {
        nextTelemetry.imuCalibration.lastAckCommand = null;
      } else {
        nextTelemetry.imuCalibration.lastAckCommand = asFiniteNumber(
          incomingCalibration.lastAckCommand,
          nextTelemetry.imuCalibration.lastAckCommand ?? 0
        );
      }
    }

    if (typeof incomingCalibration.lastAckResult === 'string') {
      nextTelemetry.imuCalibration.lastAckResult = incomingCalibration.lastAckResult.trim().toUpperCase();
    }

    if (Object.prototype.hasOwnProperty.call(incomingCalibration, 'updatedAt')) {
      nextTelemetry.imuCalibration.updatedAt = asFiniteNumber(
        incomingCalibration.updatedAt,
        nextTelemetry.imuCalibration.updatedAt ?? Date.now()
      );
    }
  }

  if (typeof newTelemetry.flightMode === 'string' && newTelemetry.flightMode.trim()) {
    nextTelemetry.flightMode = newTelemetry.flightMode.trim();
  }

  if (typeof newTelemetry.systemStatus === 'string' && newTelemetry.systemStatus.trim()) {
    nextTelemetry.systemStatus = newTelemetry.systemStatus.trim();
  }

  if (typeof newTelemetry.armed === 'boolean') {
    nextTelemetry.armed = newTelemetry.armed;
  }

  if (newTelemetry.hardware && typeof newTelemetry.hardware === 'object') {
    const incomingHardware = newTelemetry.hardware;
    if (incomingHardware.pixhawk && typeof incomingHardware.pixhawk === 'object') {
      systemState.hardware.pixhawk = {
        ...systemState.hardware.pixhawk,
        ...incomingHardware.pixhawk
      };
    }
    if (incomingHardware.motors && typeof incomingHardware.motors === 'object') {
      for (const side of ['left', 'right']) {
        if (incomingHardware.motors[side] && typeof incomingHardware.motors[side] === 'object') {
          systemState.hardware.motors[side] = {
            ...systemState.hardware.motors[side],
            ...incomingHardware.motors[side]
          };
        }
      }
    }
  }

  systemState.telemetry = nextTelemetry;
  if (Boolean(previous.armed) !== Boolean(nextTelemetry.armed)) {
    io.emit(nextTelemetry.armed ? 'aircraft_armed' : 'aircraft_disarmed');
  }
  refreshHardwareState();
  if (motorOutputsUpdated) {
    emitDashboardState('motor_output_update', {
      left: systemState.hardware.motors.left,
      right: systemState.hardware.motors.right,
      timestamp: Date.now()
    }, { volatile: true });
  }
  emitTelemetryUpdate();
  appendTelemetryCsv(systemState.telemetry);
}

function updateConnectionStatus(isConnected) {
  const previousStatus = systemState.pixhawkStatus;
  systemState.isConnected = Boolean(isConnected);
  experimentLive.linkDown=!isConnected;
  if(!isConnected)experimentLive.check();
  if (isConnected) {
    systemState.hardware.pixhawk.lastSeenAt = Date.now();
  }
  refreshHardwareState();

  const payload = {
    isConnected: systemState.isConnected,
    status: systemState.pixhawkStatus,
    timestamp: new Date().toISOString()
  };

  io.emit('connection_status', payload);
  if (previousStatus !== payload.status) {
    addLog(payload.isConnected ? 'INFO' : 'ERROR', `Pixhawk connection: ${payload.status}`);
  }
}

telemetrySocket.on('message', (rawMessage) => {
  try {
    const packet = JSON.parse(rawMessage.toString('utf8'));

    if(packet.kind==='experiment_sample'&&packet.v===2){
      const previous=experimentLive.actual('fc');
      if(experimentLive.ingest(packet.payload)&&packet.payload.source==='fc'){
        experimentLive.linkDown=false;experimentLive.applied('fc',packet.payload.values.fc_mode,previous??undefined);
      }
      return;
    }
    if(packet.type==='experiment_mode_rejected'){
      experimentLive.modeOutcome('fc',packet.payload?.request_id,'rejected',packet.payload?.reason);return;
    }
    if (packet.type === 'uwb') {
      if(!UWB_USB_ENABLED)acceptUwb(experimentLive,packet.payload,traditionalUwbFollowController.config,experimentCalibration);
      if (UWB_USB_ENABLED) return; // USB owns the observation; TELEM cannot overwrite it.
      // This path does not refresh any other sensor or wait for the full telemetry timer.
      systemState.telemetry = { ...systemState.telemetry,
        uwb: mergeUwbTelemetry(systemState.telemetry.uwb, packet.payload || {}) };
      emitDashboardState('uwb_update', systemState.telemetry.uwb);
      return;
    }

    if (packet.type === 'telemetry') {
      updateTelemetry(packet.payload || {});
      if (!systemState.isConnected) {
        updateConnectionStatus(true);
      }
      return;
    }

    if (packet.type === 'connection') {
      updateConnectionStatus(Boolean(packet.payload && packet.payload.connected));
      return;
    }

    if (packet.type === 'log' && packet.payload && packet.payload.message) {
      addLog(packet.payload.level || 'INFO', `[Bridge] ${packet.payload.message}`);
    }
  } catch (error) {
    addLog('ERROR', `Invalid telemetry packet: ${error.message}`);
  }
});

telemetrySocket.on('error', (error) => {
  addLog('ERROR', `Telemetry socket error: ${error.message}`);
});

telemetrySocket.bind(BRIDGE_TELEMETRY_PORT, '127.0.0.1', () => {
  addLog('INFO', `Listening bridge telemetry on 127.0.0.1:${BRIDGE_TELEMETRY_PORT}`);
});

if (usbUwbSource) {
  usbUwbSource.on('packet', packet => {
    acceptUwb(experimentLive,packet,traditionalUwbFollowController.config,experimentCalibration);
    systemState.telemetry = { ...systemState.telemetry,
      uwb: mergeUwbTelemetry(systemState.telemetry.uwb, packet) };
    emitDashboardState('uwb_update', systemState.telemetry.uwb);
  });
  usbUwbSource.on('diagnostic', message => addLog('UWB_USB', message));
  usbUwbSource.start();
}

refreshHostBoardTemperature();
setInterval(refreshHostBoardTemperature, 5000);
setInterval(refreshPeripheralState, 5000);
setInterval(refreshHardwareState, 1000);
function updateUwbPathTelemetry() {
  const now=Date.now();
  const telemetry = uwbVisionService.followSource === 'uwb+vision' ? sharedUwbControlTelemetry(now, true) : systemState.telemetry;
  const path={...uwbPathPlanner.update(now,telemetry),
    controlEnabled:!UWB_USB_ENABLED||config.uwb_usb.vessel_control_enabled===true};
  systemState.telemetry={...systemState.telemetry,uwbPath:path};
  emitDashboardState('uwb_path_update',path);
}
const uwbPathTimer=setInterval(updateUwbPathTelemetry,100);
const uwbFollowTimer = setInterval(updateUwbFollow, Math.round(1000 / UWB_FOLLOW_RATE_HZ));
const manualRoverSlewTimer = setInterval(updateManualRoverSlew, Math.round(1000 / ROVER_MANUAL_SLEW_RATE_HZ));
manualRoverSlewTimer.unref();
if (GIMBAL_AUTO_CONNECT) {
  startGimbalLoop();
  openGimbalPort();
}

app.get('/api/status', (req, res) => {
  refreshPeripheralState();
  refreshHardwareState();
  if (String(cameraConfig.transport || '').toLowerCase() !== 'local') {
    const directUrl = buildDirectCameraUrl(req, '/stream.mjpg');
    if (directUrl) systemState.camera = { ...systemState.camera, sourceUrl: directUrl, openUrl: directUrl };
  }
  res.json({
    success: true,
    controlSession: controlAccess.state(req.controlSession, String(req.headers['x-manta-client'] || '')),
    timestamp: new Date().toISOString(),
    data: systemState,
    limits: {
      throttle: {
        min: Math.max(ROVER_THROTTLE_MIN, -ROVER_MANUAL_THROTTLE_LIMIT),
        max: Math.min(ROVER_THROTTLE_MAX, ROVER_MANUAL_THROTTLE_LIMIT),
        commissioningLimitPercent: ROVER_MANUAL_THROTTLE_LIMIT
      },
      steering: {
        min: Math.max(ROVER_STEERING_MIN, -ROVER_MANUAL_STEERING_LIMIT),
        max: Math.min(ROVER_STEERING_MAX, ROVER_MANUAL_STEERING_LIMIT),
        commissioningLimitPercent: ROVER_MANUAL_STEERING_LIMIT_PERCENT
      },
      pwm: { min: PWM_MIN, max: PWM_MAX, center: PWM_CENTER }
    },
    roverChannels: {
      left: ROVER_LEFT_CHANNEL,
      right: ROVER_RIGHT_CHANNEL
    },
    roverControl: {
      protocol: ROVER_CONTROL_PROTOCOL,
      manualPropulsion: 'dual_thrust',
      manualLogicVersion: 'dual_thrust_v4',
      manualDirectionPolicy: { turning: 'both_forward', reverse: 'both_motors_straight', weakerMotorBaseRatio: 0.2 },
      pilotSteering: systemState.telemetry.pilotSteering || { type: null, ready: false },
      manualTurnMapping: { right: 'left_more_right_less', left: 'right_more_left_less', straight: 'both_motors_equal' },
      axes: { steering: 'MANUAL_CONTROL.y', throttle: 'MANUAL_CONTROL.z' },
      commandTimeoutMs: ROVER_COMMAND_TIMEOUT_MS,
      smoothing: {
        rateHz: ROVER_MANUAL_SLEW_RATE_HZ,
        throttleDeadbandPercent: ROVER_MANUAL_THROTTLE_DEADBAND,
        steeringDeadbandDeg: ROVER_MANUAL_STEERING_DEADBAND,
        inputExpo: ROVER_MANUAL_INPUT_EXPO,
        throttleAccelPercentS: manualRoverSlew.config.throttleAccelPerS,
        throttleDecelPercentS: manualRoverSlew.config.throttleDecelPerS,
        steeringSlewDegS: manualRoverSlew.config.steeringRatePerS,
        reverseNeutralMs: manualRoverSlew.config.reverseNeutralMs,
        sideSwitchNeutralMs: manualRoverSlew.config.sideSwitchNeutralMs,
        turnEnter: manualRoverSlew.config.turnEnter,
        turnExit: manualRoverSlew.config.turnExit
      }
    }
  });
});

app.get('/api/telemetry', (req, res) => {
  res.json({
    success: true,
    timestamp: new Date().toISOString(),
    telemetry: systemState.telemetry
  });
});

app.get('/api/uwb-follow/state', (_req, res) => {
  res.json({
    success: true,
    enabled: UWB_FOLLOW_ENABLED,
    trackingMethod: uwbTrackingMethod,
    followMode: uwbFollowMode,
    followModes: FOLLOW_MODES,
    sideFollow: { ...sideUwbFollowController.options, requiresGps: false,
      receiverFovHalfDeg: sideUwbFollowController.receiverFovHalfDeg },
    trackingMethods: {
      traditional: { available: true, controllerProfile: traditionalUwbFollowController.config.controllerProfile, propulsion: UWB_ACRO ? 'acro_velocity' : UWB_RELATIVE_NMPC ? 'optional_gps_relative_nmpc' : UWB_RELATIVE_IMU ? 'uwb_imu_optional_gps_speed' : 'dual_motor', controlMode: UWB_ACRO ? 'relative_acro' : 'relative_manual', requiredFlightMode: UWB_ACRO ? 'ACRO' : 'MANUAL', outputLogicVersion: UWB_ACRO ? 'traditional_acro_v1' : UWB_RELATIVE_NMPC ? 'relative_nmpc_forward_arc_v1' : UWB_RELATIVE_IMU ? 'relative_optional_gps_v1' : 'traditional_dual_v1' },
      neural: {
        available: neuralUwbFollowController !== null,
        controllerProfile: 'smart_usv_ppo',
        controlMode: UWB_ACRO ? 'relative_acro' : 'relative_manual',
        requiredFlightMode: UWB_ACRO ? 'ACRO' : 'MANUAL',
        propulsion: UWB_ACRO ? 'acro_velocity' : UWB_RELATIVE_NMPC ? 'optional_gps_relative_nmpc' : UWB_RELATIVE_IMU ? 'uwb_imu_optional_gps_speed' : 'dual_thrust',
        propulsionLogicVersion: UWB_ACRO ? 'neural_acro_v1' : 'dual_thrust_v4',
        model: neuralUwbFollowController ? path.basename(neuralUwbFollowController.actor.modelPath) : null,
        loadError: neuralUwbFollowLoadError,
        actionOutput: ['desired_speed_mps', 'absolute_heading_deg_clockwise_from_north'],
        observationSize: 20
      }
    },
    config: {
      executionMode: uwbFollowController.config.executionMode,
      pathFollow: traditionalUwbFollowController.config.pathFollow,
      vesselControlEnabled: !UWB_USB_ENABLED||config.uwb_usb.vessel_control_enabled===true,
      gpsSpeedClosedLoop: uwbFollowController.config.gpsSpeedClosedLoop,
      relativeNmpc: uwbFollowController.config.relativeNmpc,
      prediction: intermittentUwbFollow.config,
      measurementFilter: config.uwb_measurement_filter || {},
      followingDistanceM: uwbFollowController.config.followingDistanceM,
      controllerProfile: uwbFollowController.config.controllerProfile,
      traditionalHeadingGain: uwbFollowController.config.traditionalHeadingGain,
      traditionalYawRateDamping: uwbFollowController.config.traditionalYawRateDamping,
      traditionalMinimumTurnSpeedScale: uwbFollowController.config.traditionalMinimumTurnSpeedScale,
      safetyDistanceM: uwbFollowController.config.safetyDistanceM,
      safetyResumeDistanceM: uwbFollowController.config.safetyResumeDistanceM,
      hardStopEnabled: uwbFollowController.config.hardStopEnabled,
      hardStopResumeDistanceM: uwbFollowController.config.hardStopResumeDistanceM,
      closeApproachEnabled: uwbFollowController.config.closeApproachEnabled,
      closeApproachMinSpeedMps: uwbFollowController.config.closeApproachMinSpeedMps,
      closeApproachMaxSpeedMps: uwbFollowController.config.closeApproachMaxSpeedMps,
      closeApproachMinThrottlePercent: uwbFollowController.config.closeApproachMinThrottlePercent,
      closeApproachMaxThrottlePercent: uwbFollowController.config.closeApproachMaxThrottlePercent,
      distanceHoldUpperM: uwbFollowController.config.distanceHoldUpperM,
      distanceRecoveryResumeM: uwbFollowController.config.distanceRecoveryResumeM,
      maxSpeedMps: uwbFollowController.config.maxSpeedMps,
      maxReverseSpeedMps: uwbFollowController.config.maxReverseSpeedMps,
      maxYawRateDegS: uwbFollowController.config.maxYawRateDegS,
      rangeGain: uwbFollowController.config.rangeGain,
      rangeRateGain: uwbFollowController.config.rangeRateGain,
      rangeIntegralGain: uwbFollowController.config.rangeIntegralGain,
      rangeIntegralLimitMps: uwbFollowController.config.rangeIntegralLimitMps,
      bearingGain: uwbFollowController.config.bearingGain,
      bearingRateGain: uwbFollowController.config.bearingRateGain,
      bearingSlowdownDeg: uwbFollowController.config.bearingSlowdownDeg,
      bearingStopDeg: uwbFollowController.config.bearingStopDeg,
      relativeThrottleLimitPercent: uwbFollowController.config.relativeThrottleLimitPercent,
      relativeSteeringLimitDeg: uwbFollowController.config.relativeSteeringLimitDeg,
      controlModes: UWB_ACRO ? ['relative_acro'] : ['relative_manual'],
      trackingMethods: ['traditional', 'neural'],
      commissioningMode: uwbFollowController.config.commissioningMode,
      effectiveSpeedLimitMps: Math.min(
        uwbFollowController.config.maxSpeedMps,
        uwbFollowController.config.commissioningMode
          ? uwbFollowController.config.commissioningSpeedMps
          : uwbFollowController.config.maxSpeedMps
      )
    },
    state: uwbFollowState,
    testLog: uwbTestLogger.state()
  });
});

app.post('/api/uwb-follow/method', (req, res) => {
  const result = selectUwbTrackingMethod(req.body?.method);
  if (!result.ok) return res.status(409).json({ success: false, message: result.error, state: uwbFollowState });
  return res.json({ success: true, trackingMethod: result.method, state: uwbFollowState });
});

app.post('/api/uwb-follow/mode', (req, res) => {
  const result = selectUwbFollowMode(req.body?.mode, req.body?.distanceM, req.body?.angleDeg, req.body?.angleToleranceDeg);
  if (!result.ok) return res.status(409).json({ success: false, message: result.error, state: uwbFollowState });
  return res.json({ success: true, followMode: uwbFollowMode, state: uwbFollowState });
});

app.get('/api/uwb-follow/logs', (_req, res) => {
  try {
    if (!fs.existsSync(UWB_TEST_LOG_DIR)) {
      return res.json({ success: true, active: uwbTestLogger.state(), logs: [] });
    }
    const logs = fs.readdirSync(UWB_TEST_LOG_DIR, { withFileTypes: true })
      .filter((entry) => entry.isFile() && /^uwb_[A-Za-z0-9_.-]+\.csv$/.test(entry.name))
      .map((entry) => {
        const stats = fs.statSync(path.join(UWB_TEST_LOG_DIR, entry.name));
        return {
          fileName: entry.name,
          size: stats.size,
          createdAt: stats.birthtime.toISOString(),
          modifiedAt: stats.mtime.toISOString(),
          downloadUrl: `/api/uwb-follow/logs/${encodeURIComponent(entry.name)}/download`
        };
      })
      .sort((left, right) => right.modifiedAt.localeCompare(left.modifiedAt));
    return res.json({ success: true, active: uwbTestLogger.state(), logs });
  } catch (error) {
    return res.status(500).json({ success: false, message: error.message });
  }
});

app.get('/api/uwb-follow/logs/:fileName/download', (req, res) => {
  const fileName = String(req.params.fileName || '');
  if (path.basename(fileName) !== fileName || !/^uwb_[A-Za-z0-9_.-]+\.csv$/.test(fileName)) {
    return res.status(400).json({ success: false, message: 'Invalid UWB log file name' });
  }
  const filePath = path.join(UWB_TEST_LOG_DIR, fileName);
  if (!fs.existsSync(filePath)) {
    return res.status(404).json({ success: false, message: 'UWB test log not found' });
  }
  return res.download(filePath, fileName);
});

app.post('/api/uwb-follow/start', startUwbFollowRequest = async (req, res) => {
  const automatic = req.uwbAutoResume === true;
  if (automatic && (!uwbAutoResume.enabled || !uwbAutoResume.pending || !uwbAutoResume.attempting)) {
    return res.status(409).json({ success: false, message: 'auto_resume_cancelled' });
  }
  if (!UWB_FOLLOW_ENABLED) {
    return res.status(409).json({ success: false, message: 'UWB follow is disabled in config' });
  }
  if (uwbFollowTransitionBusy) {
    return res.status(409).json({ success: false, message: 'start_in_progress', state: uwbFollowState });
  }
  if (uwbFollowState.active) {
    return res.json({ success: true, alreadyActive: true, state: uwbFollowState });
  }
  if (!automatic && uwbAutoResume.pending && !req.body?.trackingMethod) {
    return res.status(202).json({ success: true, searching: true, alreadySearching: true, state: uwbFollowState });
  }
  if (!automatic) uwbAutoResume.cancel();

  if (req.body?.trackingMethod) {
    const selected = selectUwbTrackingMethod(req.body.trackingMethod);
    if (!selected.ok) return res.status(409).json({ success: false, message: selected.error, state: uwbFollowState });
  }

  intermittentUwbFollow.reset();
  uwbFollowController.reset();
  uwbGpsDriftHold.reset();
  lastUwbPointApproach.reset();
  const initialPreflight = requireUwbFollowStartClearance('auto');
  if (!initialPreflight.safe) {
    if (!automatic && !UWB_HOLD_ON_POSITION_LOSS && initialPreflight.reason === 'uwb_stale') {
      // Retain the explicit follow request, without entering mode/arm startup.
      uwbFollowTransitionId += 1;
      sendUwbFollowStop('awaiting_trusted_uwb');
      disarmAndReturnManual('uwb_search');
      uwbFollowControlMode = 'auto';
      uwbAutoResume.search();
      publishUwbFollowState({ ...idleUwbFollowResult('awaiting_trusted_uwb', 'awaiting_signal'),
        waitingReason: 'uwb_stale' }, false);
      addLog('UWB_FOLLOW', 'Operator requested follow; searching for trusted UWB with neutral propulsion');
      return res.status(202).json({ success: true, searching: true, state: uwbFollowState });
    }
    if (automatic) uwbAutoResume.attemptFailed(initialPreflight.reason);
    sendUwbFollowStop(initialPreflight.reason);
    disarmAndReturnManual(initialPreflight.reason);
    publishUwbFollowState(initialPreflight, false);
    return res.status(409).json({ success: false, message: initialPreflight.reason, state: uwbFollowState });
  }

  uwbFollowControlMode = initialPreflight.controlMode;
  const requiredFlightMode = initialPreflight.requiredFlightMode;

  const transitionId = ++uwbFollowTransitionId;
  // One bounded transaction, not a new timeout for each mode/arm stage.
  const resumeDeadline = automatic ? Date.now() + (uwbAutoResume.p.wait_timeout_ms ?? 5000) : null;
  uwbFollowTransitionBusy = true;
  sendUwbFollowStop('start_sequence');

  try {
    if (systemState.telemetry.armed === true) {
      publishUwbFollowState(idleUwbFollowResult('disarming', 'disarming', initialPreflight), false);
      sendMavlinkCommand('DISARM', { reason: 'uwb_follow_start' });
      await waitForFollowTelemetry('disarm', (telemetry) => telemetry.armed !== true, transitionId, { guardSensors: false, resumeDeadline });
    }

    publishUwbFollowState(idleUwbFollowResult('switching_mode', 'switching_mode', initialPreflight), false);
    sendMavlinkCommand('SET_MODE', { mode: requiredFlightMode, reason: 'uwb_follow_start' });
    await waitForFollowTelemetry(
      `${requiredFlightMode.toLowerCase()}_mode`,
      (telemetry) => String(telemetry.flightMode || '').toUpperCase() === requiredFlightMode,
      transitionId, { resumeDeadline }
    );

    const armedPreflight = requireUwbFollowStartClearance();
    if (!armedPreflight.safe) throw new Error(armedPreflight.reason);
    publishUwbFollowState(idleUwbFollowResult('arming', 'arming', armedPreflight), false);
    sendMavlinkCommand('ARM', { reason: 'uwb_follow_start' });
    await waitForFollowTelemetry('arming', (telemetry) => telemetry.armed === true, transitionId, { timeoutMs: 8000, resumeDeadline });
    if (automatic) {
      uwbAutoResume.clearWindow();
      publishUwbFollowState(idleUwbFollowResult('confirming_recovered_uwb', 'confirming_signal'), false);
      await waitForFollowTelemetry('recovered_uwb', () => uwbAutoResume.observe(
        Date.now(), sharedUwbControlTelemetry(Date.now()), requireUwbFollowStartClearance(), { duringAttempt: true }
      ), transitionId, { resumeDeadline });
    }

    uwbFollowController.reset();
    const now = Date.now();
    const controlTelemetry = sharedUwbControlTelemetry(now, true);
    let result = uwbFollowController.update({
      now,
      telemetry: controlTelemetry,
      connected: systemState.isConnected,
      controlMode: uwbFollowControlMode
    });
    if (!result.safe) throw new Error(result.reason);
    if (controlTelemetry.guidanceSource) {
      result.followSource = 'uwb+vision';
      result.guidanceSource = controlTelemetry.guidanceSource;
      result.fusionReason = controlTelemetry.fusionReason;
    }
    uwbAutoResume.started(sharedUwbControlTelemetry(now), now, automatic);
    result = uwbAutoResume.ramp(result, now);
    // Establish an actual neutral ACRO command before publishing an active
    // session. Otherwise the watchdog may see the pre-arming stale lease before
    // the first follow timer tick and immediately disarm a successful start.
    if (result.controlMode === 'relative_acro' || result.relativeImuControl) {
      sendUwbRelativeDrive({ ...result, forwardSpeedMps: 0, yawRateDegS: 0,
        throttlePercent: 0, steeringDegrees: 0 });
    }
    uwbFollowTransitionBusy = false;
    publishUwbFollowState(result, true);
    startUwbTestLog(result);
    addLog('UWB_FOLLOW', `${automatic ? 'Automatically resumed' : 'Operator started'} ${uwbTrackingMethod}/${uwbFollowControlMode} UWB target following after ${requiredFlightMode} mode and arming`);
    return res.json({ success: true, state: uwbFollowState });
  } catch (error) {
    const reason = String(error && error.message ? error.message : 'start_failed');
    if (transitionId === uwbFollowTransitionId) {
      uwbFollowTransitionBusy = false;
      uwbFollowTransitionId += 1;
      uwbFollowController.reset();
      sendUwbFollowStop(reason);
      disarmAndReturnManual(reason);
      publishUwbFollowState(idleUwbFollowResult(reason), false);
      uwbFollowControlMode = 'auto';
      if (automatic) uwbAutoResume.attemptFailed(reason);
      addLog('SAFETY', `UWB follow start rejected: ${reason}`);
    }
    return res.status(409).json({ success: false, message: reason, state: uwbFollowState });
  }
});

app.post('/api/uwb-follow/stop', (_req, res) => {
  stopUwbFollow('manual_stop', { disarm: true });
  res.json({ success: true, state: uwbFollowState });
});

app.get('/api/motors', (req, res) => {
  res.json({
    success: true,
    motors: systemState.motorStatus,
    roverControl: systemState.roverControl
  });
});

app.get('/api/logs', (req, res) => {
  const requested = Number.parseInt(String(req.query.limit || '100'), 10);
  const limit = Number.isFinite(requested) && requested > 0 ? requested : 100;
  res.json({
    success: true,
    logs: systemState.logs.slice(-limit)
  });
});

app.get('/api/logs/download', (req, res) => {
  if (!fs.existsSync(FLIGHT_CSV_FILE)) {
    res.status(404).json({ success: false, message: 'No flight log available yet' });
    return;
  }
  res.download(FLIGHT_CSV_FILE, 'flight_data.csv');
});

app.post('/api/control/rover', (req, res) => {
  const { throttle, steering } = req.body || {};
  const sourceLabel = isVisionActive() ? 'VISION' : 'REST';
  const result = applyRoverControl({ throttle, steering }, sourceLabel);
  if (!result.ok) {
    res.status(400).json({ success: false, message: result.error });
    return;
  }
  res.json({ success: true, data: result });
});

app.post('/api/control/motor', (req, res) => {
  const body = req.body || {};
  const items = Array.isArray(body.motors) ? body.motors : [{ channel: body.channel, pwm: body.pwm }];
  const results = items.map((it) => handleMotorControl(it.channel, it.pwm, isVisionActive() ? 'VISION' : 'REST'));
  const bad = results.find((r) => !r.ok);
  if (bad) return res.status(400).json({ success: false, message: bad.error });
  res.json({ success: true });
});

const VISION_SCRIPT = path.join(PROJECT_ROOT, 'scripts', 'vision_face_controller.py');
const PYTHON_EXEC = process.env.PYTHON_EXEC || 'python3';
let visionProcess = null;

function isVisionActive() {
  return Boolean(visionProcess && visionProcess.exitCode === null && !visionProcess.killed);
}

function startVision() {
  if (isVisionActive()) return { ok: true, alreadyRunning: true };
  if (!fs.existsSync(VISION_SCRIPT)) return { ok: false, error: 'vision script not found' };
  try {
    const child = spawn(PYTHON_EXEC, ['-u', VISION_SCRIPT], {
      cwd: PROJECT_ROOT,
      stdio: ['ignore', 'pipe', 'pipe']
    });
    visionProcess = child;
    let stdoutBuf = '';
    child.stdout.on('data', (d) => {
      stdoutBuf += String(d);
      let idx;
      while ((idx = stdoutBuf.indexOf('\n')) !== -1) {
        const line = stdoutBuf.slice(0, idx).trimEnd();
        stdoutBuf = stdoutBuf.slice(idx + 1);
        if (!line) continue;
        if (line.startsWith('DETECT:')) {
          try {
            const det = JSON.parse(line.slice(7));
            systemState.vision.detections = det;
            emitDashboardState('vision_detections', det);
          } catch (_) {}
        } else {
          addLog('VISION', line);
        }
      }
    });
    child.stderr.on('data', (d) => addLog('VISION_ERR', String(d).trimEnd()));
    child.on('exit', (code, signalName) => {
      addLog('VISION', `Vision controller exited code=${code} signal=${signalName || ''}`);
      visionProcess = null;
      systemState.vision.active = false;
      io.emit('vision_state', systemState.vision);
    });
    systemState.vision.active = true;
    io.emit('vision_state', systemState.vision);
    addLog('COMMAND', 'Vision tracking started');
    return { ok: true };
  } catch (error) {
    return { ok: false, error: error.message };
  }
}

function stopVision() {
  if (isVisionActive()) {
    try { visionProcess.kill('SIGTERM'); } catch (_) {}
  }
  systemState.vision.active = false;
  forceNeutralRoverControl('VISION_STOP', 'vision_stopped');
  io.emit('vision_state', systemState.vision);
  addLog('COMMAND', 'Vision tracking stopped');
  return { ok: true };
}

app.post('/api/vision/start', (_req, res) => {
  stopVision();
  res.status(410).json({
    success: false,
    active: false,
    message: 'Deprecated rover vision controller is disabled. Use /api/gimbal/track/start with mode face or swimmer.'
  });
});

app.post('/api/vision/stop', (_req, res) => {
  stopVision();
  res.json({ success: true, active: false });
});

app.get('/api/vision/state', (_req, res) => {
  res.json({ success: true, active: isVisionActive(), detections: systemState.vision.detections });
});

// Reject device-specific operations instead of emitting incompatible ZTD packets.
app.use(['/api/gimbal/osd', '/api/gimbal/range', '/api/gimbal/json', '/api/gimbal/detector/start', '/api/gimbal/detector/stop', '/api/gimbal/stream/profile'], (req, res, next) => {
  if (IS_SIYI && req.method === 'POST') {
    res.status(501).json({ success: false, supported: false, message: 'This operation is unavailable on the SIYI A8 mini integration.' });
    return;
  }
  next();
});

app.get('/api/gimbal/state', (_req, res) => {
  updateGimbalDiagnostics();
  res.json({ success: true, state: { ...gimbalState, trackingActive: Boolean(gimbalState.trackingActive), trackWorkerActive: isGimbalTrackingActive() } });
});

app.get('/api/gimbal/recording/state', (_req, res) => {
  res.json({ success: true, state: buildRecordingState() });
});

app.post('/api/gimbal/recording/start', async (req, res) => {
  const current = buildRecordingState();
  if (recordingControlBusy || current.phase === 'finalizing') {
    return res.status(409).json({ success: false, code: 'RECORD_FINALIZING', message: '录像正在封装', state: current });
  }
  if (current.desired) return res.json({ success: true, active: current.active, alreadyRunning: true,
    protocol: null, streamProfile: null, recording: current.current, state: current });
  const repeated = Boolean(recordingStartPending);
  if (!repeated) {
    recordingStartPending = (async () => {
      await selectRecordingInput(String(req.body?.input || GIMBAL_RECORD_INPUT || GIMBAL_VIDEO_INPUT));
      if (!gimbalStream || !gimbalState.connected) openGimbalPort('recording');
      let protocol = null;
      let streamProfile = null;
      if (gimbalStream) {
        sendGimbalOsd(0, 'recording');
        streamProfile = sendGimbalStreamProfile(
          req.body && Number.isFinite(Number(req.body.streamIndex)) ? Number(req.body.streamIndex) : GIMBAL_RECORD_STREAM_INDEX,
          req.body && Number.isFinite(Number(req.body.quality)) ? Number(req.body.quality) : GIMBAL_RECORD_STREAM_QUALITY,
          'recording');
        protocol = sendGimbalRecordCommand('start', 'recording');
      }
      const result = startGimbalRecording(req.body || {});
      return { ...result, protocol, streamProfile };
    })().finally(() => { recordingStartPending = null; });
  }
  try {
    const result = await recordingStartPending;
    const state = buildRecordingState();
    return res.json({ success: true, active: state.active, alreadyRunning: repeated || Boolean(result.alreadyRunning),
      protocol: repeated ? null : result.protocol, streamProfile: repeated ? null : result.streamProfile,
      recording: result.recording, state });
  } catch (error) { return res.status(500).json({ success: false, message: error.message, state: buildRecordingState() }); }
});

app.post('/api/gimbal/recording/stop', async (req, res) => {
  if (recordingStartPending) { try { await recordingStartPending; } catch (_) {} }
  const state = buildRecordingState();
  if (recordingControlBusy || !state.desired) return res.json({ success: true, active: false, protocol: null,
    recording: state.current, state, recordings: listGimbalRecordings(publicBaseUrl(req)) });
  recordingControlBusy = true;
  try {
  let protocol = null;
  if (gimbalStream) {
    protocol = sendGimbalRecordCommand('stop', 'recording');
  }
  const result = await stopGimbalRecording();
  res.json({ success: true, active: false, protocol, recording: result.recording, state: buildRecordingState(), recordings: listGimbalRecordings(publicBaseUrl(req)) });
  } catch (error) { res.status(500).json({ success: false, message: error.message, state: buildRecordingState() }); }
  finally { recordingControlBusy = false; }
});

app.get('/api/gimbal/recordings', (req, res) => {
  res.json({ success: true, recordings: listGimbalRecordings(publicBaseUrl(req)), recording: buildRecordingState() });
});

app.get('/api/gimbal/recordings/:name/stream', (req, res) => {
  const filePath = resolveRecordingPath(req.params.name);
  if (!filePath || !fs.existsSync(filePath)) {
    res.status(404).json({ success: false, message: 'Recording not found' });
    return;
  }
  res.sendFile(filePath);
});

app.get('/api/gimbal/recordings/:name/download', (req, res) => {
  const filePath = resolveRecordingPath(req.params.name);
  if (!filePath || !fs.existsSync(filePath)) {
    res.status(404).json({ success: false, message: 'Recording not found' });
    return;
  }
  if (gimbalRecorder.isOpen(path.basename(filePath))) return res.status(409).json({ success: false, message: 'Recording segment is still being written' });
  res.download(filePath, path.basename(filePath));
});

app.patch('/api/gimbal/recordings/:name', async (req, res, next) => {
  try {
    const filePath = resolveRecordingPath(req.params.name);
    if (!filePath || !fs.existsSync(filePath)) {
      res.status(404).json({ success: false, message: 'Recording not found' });
      return;
    }
    const oldName = path.basename(filePath);
    if (gimbalRecorder.isOpen(oldName)) return res.status(409).json({ success: false, message: 'Recording segment is still being written' });
    const clip = gimbalRecorder.clips.get(oldName) || await recordingAlignment.lookupFile(oldName);
    if (!fs.existsSync(filePath)) return res.status(404).json({ success: false, message: 'Recording not found' });
    const targetPath = uniqueRecordingPath((req.body && req.body.name) || path.basename(filePath, '.mp4'));
    const newName = path.basename(targetPath);
    fs.renameSync(filePath, targetPath);
    try {
      if (clip) await recordingAlignment.updateFile(clip.clip_id, newName);
    } catch (error) {
      if (!fs.existsSync(filePath)) fs.renameSync(targetPath, filePath);
      throw error;
    }
    if (clip) {
      gimbalRecorder.clips.delete(oldName);
      gimbalRecorder.clips.set(newName, { ...clip, file_name: newName });
    }
    if (clip) {
      experimentLive?.event('video', 'record_phase', {
        recording_id: clip.recording_id, clip_id: clip.clip_id, message: '录像段已改名'
      }, { operation: 'clip_renamed', previous_file_name: oldName, file_name: newName });
    }
    res.json({ success: true, recording: recordingFileInfo(targetPath, publicBaseUrl(req)), recordings: listGimbalRecordings(publicBaseUrl(req)) });
  } catch (error) { next(error); }
});

app.delete('/api/gimbal/recordings/:name', async (req, res, next) => {
  try {
    const filePath = resolveRecordingPath(req.params.name);
    if (!filePath || !fs.existsSync(filePath)) {
      res.status(404).json({ success: false, message: 'Recording not found' });
      return;
    }
    const fileName = path.basename(filePath);
    if (gimbalRecorder.isOpen(fileName)) return res.status(409).json({ success: false, message: 'Recording segment is still being written' });
    const clip = gimbalRecorder.clips.get(fileName) || await recordingAlignment.lookupFile(fileName);
    if (!fs.existsSync(filePath)) return res.status(404).json({ success: false, message: 'Recording not found' });
    fs.unlinkSync(filePath);
    if (clip) {
      await recordingAlignment.updateFile(clip.clip_id, null);
      gimbalRecorder.clips.delete(fileName);
      experimentLive?.event('video', 'record_phase', {
        recording_id: clip.recording_id, clip_id: clip.clip_id, message: '录像文件已移除'
      }, { operation: 'clip_removed', file_name: fileName });
    }
    res.json({ success: true, recordings: listGimbalRecordings(publicBaseUrl(req)) });
  } catch (error) { next(error); }
});

app.post('/api/gimbal/connect', (_req, res) => {
  if (gimbalStream) {
    res.json({ success: true, alreadyOpen: true, state: gimbalState });
    return;
  }
  const ok = openGimbalPort('web');
  if (ok) {
    gimbalTxEnabled = false;
    gimbalHoldUntil = 0;
    gimbalLastFrame = buildGimbalFrame();
    gimbalState.mode = 'idle';
    gimbalState.lastCommand = 'connected';
  }
  res.status(ok ? 200 : 500).json({ success: ok, state: gimbalState, message: ok ? 'connecting' : gimbalState.lastError });
});

app.post('/api/gimbal/disconnect', (_req, res) => {
  disconnectGimbalPort();
  res.json({ success: true, state: gimbalState });
});

// A late standalone camera command must not take over the fusion camera after a source switch.
app.post(['/api/gimbal/home', '/api/gimbal/click', '/api/gimbal/beacon/calibration/start', '/api/gimbal/track/start'], (req, res, next) => {
  if (uwbVisionService.followSource !== 'uwb+vision') return next();
  const mode = req.body?.mode || req.body?.target || req.body?.detectorMode;
  if (req.path === '/api/gimbal/track/start' && mode === 'swimmer') return next();
  return res.status(409).json({ success: false, message: '自主跟随正在使用云台，请先切回仅 UWB' });
});

app.post('/api/gimbal/home', (req, res) => {
  if (!gimbalStream) {
    gimbalPendingHomeSource = 'web';
    const opened = openGimbalPort('web');
    if (!opened) {
      gimbalPendingHomeSource = '';
      res.status(500).json({ success: false, message: gimbalState.lastError || 'Gimbal serial open failed.', state: gimbalState });
      return;
    }
    res.json({ success: true, pending: true, state: gimbalState });
    return;
  }
  const body = req.body || {};
  sendGimbalHome('web', { preserveTracking: body.preserveTracking !== false });
  res.json({ success: true, state: gimbalState });
});

app.post('/api/gimbal/stop', (_req, res) => {
  stopGimbalSerial('web');
  res.json({ success: true, state: gimbalState });
});

app.post('/api/gimbal/focus/auto', (_req, res) => {
  if (!gimbalStream || !gimbalState.connected) {
    const opened = openGimbalPort('web');
    if (!opened) {
      res.status(500).json({ success: false, message: gimbalState.lastError || 'Gimbal serial open failed.', state: gimbalState });
      return;
    }
  }
  const result = sendGimbalZoomReset('web');
  res.json({ success: true, result, state: gimbalState, message: IS_SIYI ? 'SIYI A8 digital zoom reset to 1x; fixed-focus camera.' : 'Protocol 45H resets visible-light zoom; this protocol does not define autofocus.' });
});

app.post('/api/gimbal/osd', (req, res) => {
  if (!gimbalStream || !gimbalState.connected) {
    const opened = openGimbalPort('web');
    if (!opened) {
      res.status(500).json({ success: false, message: gimbalState.lastError || 'Gimbal serial open failed.', state: gimbalState });
      return;
    }
  }
  const mode = req.body && Number.isFinite(Number(req.body.mode)) ? Number(req.body.mode) : 0;
  const result = sendGimbalOsd(mode, 'web');
  res.json({ success: true, result, state: gimbalState });
});

app.post('/api/gimbal/stream/profile', (req, res) => {
  if (!gimbalStream || !gimbalState.connected) {
    const opened = openGimbalPort('web');
    if (!opened) {
      res.status(500).json({ success: false, message: gimbalState.lastError || 'Gimbal serial open failed.', state: gimbalState });
      return;
    }
  }
  const body = req.body || {};
  const result = sendGimbalStreamProfile(body.streamIndex, body.quality, 'web');
  res.json({ success: true, result, state: gimbalState });
});

app.post('/api/gimbal/range', (req, res) => {
  if (!gimbalStream || !gimbalState.connected) {
    const opened = openGimbalPort('web');
    if (!opened) {
      res.status(500).json({ success: false, message: gimbalState.lastError || 'Gimbal serial open failed.', state: gimbalState });
      return;
    }
  }
  const body = req.body || {};
  const result = sendGimbalLaserRange(body.mode || body.action || 'single', 'web');
  res.json({ success: true, result, rangeM: gimbalState.feedback ? gimbalState.feedback.laserRangeM : null, state: gimbalState });
});

app.post('/api/gimbal/track/cancel', (_req, res) => {
  if (!gimbalStream || !gimbalState.connected) {
    const opened = openGimbalPort('web');
    if (!opened) {
      res.status(500).json({ success: false, message: gimbalState.lastError || 'Gimbal serial open failed.', state: gimbalState });
      return;
    }
  }
  const result = sendGimbalCancelTrack('web');
  res.json({ success: true, result, state: gimbalState });
});

app.post('/api/gimbal/detector/start', (_req, res) => {
  if (!gimbalStream || !gimbalState.connected) {
    const opened = openGimbalPort('web');
    if (!opened) {
      res.status(500).json({ success: false, message: gimbalState.lastError || 'Gimbal serial open failed.', state: gimbalState });
      return;
    }
  }
  const result = sendGimbalDetectorPaused(false, 'web');
  res.json({ success: true, result, state: gimbalState });
});

app.post('/api/gimbal/detector/stop', (_req, res) => {
  if (!gimbalStream || !gimbalState.connected) {
    const opened = openGimbalPort('web');
    if (!opened) {
      res.status(500).json({ success: false, message: gimbalState.lastError || 'Gimbal serial open failed.', state: gimbalState });
      return;
    }
  }
  const result = sendGimbalDetectorPaused(true, 'web');
  res.json({ success: true, result, state: gimbalState });
});

app.post('/api/gimbal/json', async (req, res) => {
  if (!gimbalStream || !gimbalState.connected) {
    const opened = openGimbalPort('web');
    if (!opened) {
      res.status(500).json({ success: false, message: gimbalState.lastError || 'Gimbal serial open failed.', state: gimbalState });
      return;
    }
  }
  const body = req.body || {};
  const payloadObject = body.payload && typeof body.payload === 'object' && !Array.isArray(body.payload)
    ? body.payload
    : body;
  const payloadText = JSON.stringify(payloadObject);
  if (payloadText.length > 35) {
    res.status(400).json({ success: false, message: 'Gimbal JSON payload is limited to 35 ASCII bytes by the current frame format.', payloadText });
    return;
  }
  const beforeLength = gimbalRxBuffer.length;
  const result = sendGimbalJsonCommand(payloadText, 'api');
  const rx = await waitForGimbalRx(beforeLength, Number(body.timeoutMs || 1200));
  res.json({ success: true, result, rx, state: gimbalState });
});

app.post('/api/gimbal/click', (req, res) => {
  const body = req.body || {};
  if (![body.dx, body.dy].every(value => typeof value === 'number' && Number.isFinite(value))) {
    res.status(400).json({ success: false, message: 'Click coordinates must be finite numbers' });
    return;
  }
  if (['guided_angle', 'feedback_rate'].includes(GIMBAL_CLICK_CONTROL_MODE)) {
    const feedback = gimbalState.feedback;
    const age = Date.now() - feedback?.updatedAt;
    if (feedback?.checksumValid !== true || !Number.isFinite(feedback.yawDeg)
      || !Number.isFinite(feedback.pitchDeg) || !Number.isFinite(age) || age < 0 || age > 300) {
      res.status(409).json({ success: false, message: 'Fresh gimbal attitude required before click control', state: gimbalState });
      return;
    }
  }
  if (!gimbalStream || !gimbalState.connected) {
    const opened = openGimbalPort('web');
    if (!opened) {
      res.status(500).json({ success: false, message: gimbalState.lastError || 'Gimbal serial open failed.', state: gimbalState });
      return;
    }
  }
  if (!gimbalStream) {
    res.status(500).json({ success: false, message: 'Gimbal serial open failed.', state: gimbalState });
    return;
  }
  stopGimbalTracking(false);
  sendGimbalDetectorPaused(true, 'web:preclick');
  sendGimbalCancelTrack('web:preclick');
  const delta = sendGimbalClickTarget(body.dx, body.dy);
  res.json({ success: true, delta, state: gimbalState });
});

app.post('/api/gimbal/track/start', (req, res) => {
  const body = req.body || {};
  const mode = body.mode || body.target || body.detectorMode;
  if (body.followFusion === true) {
    if (mode !== 'swimmer' || uwbVisionService.followSource !== 'uwb+vision') {
      return res.status(409).json({ success: false, message: '请先在自主跟随中选择 UWB＋视觉融合' });
    }
    if (gimbalState.trackingActive && gimbalState.trackMode === 'swimmer' && isGimbalTrackingActive()) {
      return res.json({ success: true, active: true, alreadyRunning: true, mode, state: gimbalState });
    }
  }
  if (!gimbalStream || !gimbalState.connected) {
    const opened = openGimbalPort('web');
    if (!opened) {
      res.status(500).json({ success: false, message: gimbalState.lastError || 'Gimbal serial open failed.', state: gimbalState });
      return;
    }
  }
  if (!gimbalStream) {
    res.status(500).json({ success: false, message: 'Gimbal serial open failed.', state: gimbalState });
    return;
  }
  const result = startGimbalTracking({ mode, followFusion: body.followFusion === true });
  if (!result.ok) {
    res.status(result.statusCode || 500).json({ success: false, message: result.error, state: gimbalState });
    return;
  }
  if (!result.alreadyRunning && result.mode !== 'beacon') beginGimbalResponseCheck(`track-start:${result.mode || gimbalState.trackMode}`);
  res.json({ success: true, active: true, alreadyRunning: Boolean(result.alreadyRunning), mode: result.mode || gimbalState.trackMode, detector: result.detector || '', state: gimbalState });
});

app.post('/api/gimbal/track/stop', (_req, res) => {
  stopGimbalTracking(true);
  if (gimbalStream) beginGimbalResponseCheck('track-stop');
  res.json({ success: true, active: false, state: gimbalState });
});

app.get('/api/gimbal/beacon/calibration', (_req, res) => {
  res.json({ success: true, calibration: publicBeaconCalibrationState() });
});

app.post('/api/gimbal/beacon/calibration/start', (req, res) => {
  try {
    const calibration = startBeaconCalibrationSession(req.body || {});
    res.json({ success: true, calibration });
  } catch (error) {
    res.status(409).json({ success: false, message: error.message, calibration: publicBeaconCalibrationState() });
  }
});

app.post('/api/gimbal/beacon/calibration/capture', async (_req, res) => {
  const session = gimbalBeaconCalibrationState;
  try {
    const calibration = await captureBeaconCalibrationPoint();
    res.json({ success: true, calibration, state: gimbalState });
  } catch (error) {
    if (session === gimbalBeaconCalibrationState && session.active && !session.captureInProgress) {
      session.captureError = error.message;
      if (session.index >= session.total) {
        const resumeBeaconTracking = session.resumeBeaconTracking === true;
        session.active = false;
        session.status = 'failed';
        session.resumeBeaconTracking = false;
        if (resumeBeaconTracking) {
          const resumed = startGimbalBeaconTracking();
          if (!resumed.ok) addLog('GIMBAL_ERR', `Beacon tracking resume after calibration failure failed: ${resumed.error}`);
        }
      } else {
        session.status = 'awaiting_center';
      }
      session.message = error.message;
    }
    res.status(422).json({ success: false, message: error.message, calibration: publicBeaconCalibrationState() });
  }
});

app.post('/api/gimbal/beacon/calibration/cancel', (_req, res) => {
  const resumeBeaconTracking = gimbalBeaconCalibrationState.resumeBeaconTracking === true;
  gimbalBeaconCalibrationState = {
    active: false,
    status: 'cancelled',
    index: 0,
    total: 9,
    point: null,
    samples: [],
    result: null,
    resumeBeaconTracking: false,
    message: 'Calibration cancelled.'
  };
  stopGimbalSerial('beacon-calibration-cancel');
  if (resumeBeaconTracking) {
    const resumed = startGimbalBeaconTracking();
    if (!resumed.ok) {
      gimbalBeaconCalibrationState.message += ` Tracking resume failed: ${resumed.error}`;
      addLog('GIMBAL_ERR', gimbalBeaconCalibrationState.message);
    } else {
      gimbalBeaconCalibrationState.message = 'Calibration cancelled; Beacon tracking resumed.';
    }
  }
  res.json({ success: true, calibration: publicBeaconCalibrationState(), state: gimbalState });
});

app.post('/api/calibration/imu/start', (req, res) => {
  const blockReason = calibrationAllowedError();
  if (blockReason) {
    res.status(409).json({ success: false, message: blockReason });
    return;
  }

  const calibrationType = normalizeCalibrationType(req.body && req.body.type);
  if (!calibrationType) {
    res.status(400).json({ success: false, message: 'Invalid IMU calibration type. Only ACCEL or LEVEL is supported.' });
    return;
  }

  sendMavlinkCommand('IMU_CALIBRATION_START', { type: calibrationType });

  systemState.telemetry.imuCalibration = {
    ...systemState.telemetry.imuCalibration,
    active: true,
    mode: calibrationType,
    status: 'STARTING',
    step: '',
    stepCode: null,
    instructions: calibrationType === 'ACCEL'
      ? '6-point IMU calibration started. Waiting for the FCU pose request.'
      : 'Level calibration command sent. Keep the rover level and still.',
    progress: calibrationType === 'ACCEL' ? 0 : null,
    lastAckCommand: 241,
    lastAckResult: '',
    updatedAt: Date.now()
  };

  emitTelemetryUpdate();
  addLog('COMMAND', calibrationType === 'ACCEL' ? 'Started IMU 6-position calibration' : 'Started IMU level calibration');

  res.json({
    success: true,
    message: calibrationType === 'ACCEL' ? '6-point IMU calibration started' : 'Level calibration started',
    telemetry: systemState.telemetry
  });
});

app.post('/api/calibration/imu/confirm', (req, res) => {
  const blockReason = calibrationAllowedError();
  if (blockReason) {
    res.status(409).json({ success: false, message: blockReason });
    return;
  }

  if (!systemState.telemetry.imuCalibration.active) {
    res.status(409).json({ success: false, message: 'There is no active 6-point IMU calibration.' });
    return;
  }

  const requestedStepCode = req.body && Object.prototype.hasOwnProperty.call(req.body, 'positionCode')
    ? req.body.positionCode
    : systemState.telemetry.imuCalibration.stepCode;
  const positionCode = Number.parseInt(String(requestedStepCode ?? ''), 10);
  const positionName = IMU_CALIBRATION_POSITIONS[positionCode];

  if (!positionName) {
    res.status(400).json({ success: false, message: 'There is no pose ready to confirm yet. Wait for the FCU prompt.' });
    return;
  }

  sendMavlinkCommand('IMU_CALIBRATION_CONFIRM', { positionCode });

  systemState.telemetry.imuCalibration = {
    ...systemState.telemetry.imuCalibration,
    active: true,
    mode: 'ACCEL',
    status: 'CONFIRMING_POSITION',
    step: positionName,
    stepCode: positionCode,
    instructions: `${positionName} confirmed. Waiting for the next FCU step.`,
    updatedAt: Date.now()
  };

  emitTelemetryUpdate();
  addLog('COMMAND', `Confirmed IMU calibration pose: ${positionName}`);

  res.json({
    success: true,
    message: `${positionName} pose confirmation sent`,
    telemetry: systemState.telemetry
  });
});

app.post('/api/system/reboot', (req, res) => {
  addLog('WARNING', 'System reboot requested from dashboard (not implemented)');
  res.status(501).json({
    success: false,
    message: 'Reboot is not implemented in this build. Please reboot host manually via SSH.'
  });
});

app.post('/api/emergency/stop', (req, res) => {
  const requestedAt = Date.now();
  addLog('CRITICAL', 'Emergency stop triggered');
  uwbVisionService.stop();
  stopUwbFollow('emergency_stop');

  for (let channel = 1; channel <= 8; channel += 1) {
    systemState.motorStatus[`ch${channel}`] = PWM_CENTER;
  }

  systemState.roverControl = {
    throttle: 0,
    steering: 0,
    leftPwm: PWM_CENTER,
    rightPwm: PWM_CENTER
  };

  sendMavlinkCommand('EMERGENCY_STOP', {
    throttle: 0,
    steering: 0,
    protocol: ROVER_CONTROL_PROTOCOL
  });
  disarmAndReturnManual('emergency_stop');
  controlAccess.clearDisconnectedOwner('emergency_stop');
  // A queued DISARM is not a flight-controller confirmation. Only incoming
  // FCU telemetry may change armed state or emit aircraft_disarmed.
  io.emit('motor_update', {
    channel: 0,
    pwm: PWM_CENTER,
    timestamp: new Date().toISOString()
  });

  res.json({ success: true, requestedAt, confirmed: false, message: 'Emergency stop requested; awaiting FCU confirmation' });
});

app.get('/health', (req, res) => {
  res.json({
    status: 'ok',
    timestamp: Date.now(),
    bridge: {
      host: BRIDGE_HOST,
      commandPort: BRIDGE_COMMAND_PORT,
      telemetryPort: BRIDGE_TELEMETRY_PORT
    },
    runtime: {
      nodeVersion: process.version
    }
  });
});

app.use('/api', (req, res) => {
  res.status(404).json({ success: false, message: `API route not found: ${req.method} ${req.path}` });
});

app.use((error, _req, res, _next) => {
  const badJson = error && error.type === 'entity.parse.failed';
  const status = Number(error?.status) >= 400 && Number(error?.status) < 500 ? Number(error.status) : 500;
  if (status === 500) console.error(`[HTTP] ${error && error.stack ? error.stack : error}`);
  res.status(status).json({
    success: false,
    message: badJson ? 'Invalid JSON request body' : status === 500 ? 'Internal server error' : 'Unsupported or oversized request body'
  });
});

io.on('connection', (socket) => {
  mediaPreviewDemand.trackSocket(socket);
  addLog('INFO', `Web client connected: ${socket.id}`);
  socket.emit('control_session', controlAccess.state(socket.data.controlSession, socket.data.controlClient));
  socket.emit('system_state', systemState);

  socket.on('motor_control', (data = {}) => {
    if (!controlAccess.authorizeSocket(socket, true)) return;
    const result = handleMotorControl(data.channel, data.pwm, `WEB:${socket.id}`);
    if (!result.ok) {
      socket.emit('error_message', { message: result.error });
    }
  });

  socket.on('rover_drive', (data = {}) => {
    if (!controlAccess.authorizeSocket(socket, true)) return;
    const result = applyRoverControl({ throttle: data.throttle, steering: data.steering }, `SOCKET:${socket.id}`);
    if (!result.ok) {
      socket.emit('error_message', { message: result.error });
      return;
    }
    socket.emit('rover_drive_ack', result);
  });

  socket.on('arm', () => {
    if (!controlAccess.authorizeSocket(socket, true)) return;
    refreshHardwareState();
    if (!systemState.isConnected || systemState.telemetry.imuCalibration?.active
      || uwbFollowState.active || uwbFollowTransitionBusy || uwbFollowState.autoResumePending) {
      socket.emit('error_message', { message: 'Arming unavailable: check Pixhawk link, calibration and follow mode' });
      return;
    }
    if (systemState.telemetry.armed) {
      socket.emit('aircraft_armed', { armed: true, alreadyArmed: true });
      return;
    }

    sendMavlinkCommand('ARM');
    addLog('COMMAND', 'ARM command sent');
  });

  socket.on('disarm', () => {
    if (!controlAccess.authorizeSocket(socket, false)) return;
    stopUwbFollow('operator_disarm');
    controlAccess.clearDisconnectedOwner('operator_disarm');
    if (!systemState.telemetry.armed) {
      socket.emit('info_message', { message: 'Rover already disarmed' });
      return;
    }

    disarmAndReturnManual('operator_disarm');
    addLog('COMMAND', 'DISARM command sent');
  });

  socket.on('request_telemetry', () => {
    if (!controlAccess.authorizeSocket(socket, false)) return;
    if (!wifiDelivery.enqueue(socket, 'telemetry_update', systemState.telemetry)) {
      socket.emit('telemetry_update', systemState.telemetry);
    }
  });

  socket.on('disconnect', () => {
    addLog('INFO', `Web client disconnected: ${socket.id}`);
    controlAccess.disconnectSocket(socket);
  });

  socket.on('error', (error) => {
    addLog('ERROR', `Socket error (${socket.id}): ${error}`);
  });
});

refreshExperimentModes();
for(const source of ['fc','att','imu','pwm'])experimentLive.setExpected(source,true);
experimentLive.setExpected('uwb',UWB_USB_ENABLED||config.uwb_dual?.enabled!==false);
experimentLive.setExpected('gimbal',gimbalConfig.enabled!==false);
if(experimentConfigError)experimentJournal.listenerError=experimentConfigError;
else experimentJournal.listen().catch(error=>{experimentJournal.listenerError='日志通信接口不可用：'+error.message;});
const experimentClock=setInterval(()=>{
  experimentLive.check();
  if(!experimentJournal.finishing)experimentLive.overview();
},50);
const experimentPush=setInterval(()=>experimentLive.publish(experimentLive.snapshot()),250);
experimentClock.unref();experimentPush.unref();
const stopExperimentSnapshot = startExperimentSnapshot(() => ({
  telemetry: systemState.telemetry,
  hardware: systemState.hardware,
  roverControl: systemState.roverControl,
  follow: uwbFollowState,
  vision: systemState.vision,
  gimbal: gimbalState,
  gimbalTrackTarget,
  channels: { left: ROVER_LEFT_CHANNEL, right: ROVER_RIGHT_CHANNEL },
  neutralPwm: PWM_CENTER
}));

httpServer.listen(WEB_PORT, WEB_HOST, () => {
  console.log(`
╔═══════════════════════════════════════════════════════╗
║       RK3588 + Pixhawk Rover Control Started         ║
╚═══════════════════════════════════════════════════════╝

Web Server: http://${WEB_HOST}:${WEB_PORT}
Socket.io: ws://${WEB_HOST}:${WEB_PORT}
Dashboard: http://localhost:${WEB_PORT}
Bridge CMD: udp://${BRIDGE_HOST}:${BRIDGE_COMMAND_PORT}
Bridge TEL: udp://127.0.0.1:${BRIDGE_TELEMETRY_PORT}

Press Ctrl+C to stop
  `);

  addLog('INFO', 'Server started successfully');
  cleanupStaleGimbalTrackWorkers('server-start');
  if (GIMBAL_FACE_KEEP_WARM && GIMBAL_FACE_TRACK.enabled !== false) {
    const warmTimer = setTimeout(() => {
      const result = startGimbalTracking({ mode: 'face', warmOnly: true });
      if (!result.ok) addLog('GIMBAL_TRACK_ERR', `Face tracker prewarm failed: ${result.error}`);
    }, 750);
    warmTimer.unref();
  }

  try {
    bonjour = new Bonjour();
    mantaBonjourService = bonjour.publish({
      name: MANTA_SERVICE_NAME,
      type: 'manta',
      protocol: 'tcp',
      port: WEB_PORT,
      txt: {
        role: 'control',
        health: '/health',
        recordings: '/api/gimbal/recordings'
      }
    });
    addLog('INFO', `Bonjour service announced: ${MANTA_SERVICE_NAME}._manta._tcp:${WEB_PORT}`);
  } catch (error) {
    addLog('WARN', `Bonjour service unavailable: ${error.message}`);
  }
});

let bonjour = null;
let mantaBonjourService = null;

let shutdownStarted = false;

function shutdown() {
  if (shutdownStarted) return;
  shutdownStarted = true;
  const recordingClosed = gimbalRecorder.stop();
  closeMediaFrameSubscription();
  const forceExitTimer = setTimeout(() => {
    console.error('[Shutdown] Force exit after timeout');
    process.exit(0);
  }, gimbalRecorder.state().phase === 'finalizing' ? 12000 : 2500);
  forceExitTimer.unref();

  usbUwbSource?.close();
  stopExperimentSnapshot();
  clearInterval(experimentClock);clearInterval(experimentPush);experimentJournal.close();
  controlAccess.close();
  wifiDelivery.close();
  flushTelemetryCsv(true);
  addLog('INFO', 'Server shutting down');
  clearInterval(uwbPathTimer);
  clearInterval(uwbFollowTimer);
  clearInterval(manualRoverSlewTimer);
  stopUwbFollow('server_shutdown', { disarm: true });

  if (isVisionActive()) {
    try { visionProcess.kill('SIGTERM'); } catch (_) {}
  }

  stopGimbalTracking(false);
  if (gimbalTrackProcess && gimbalTrackProcess.exitCode === null && !gimbalTrackProcess.killed) {
    try { gimbalTrackProcess.kill('SIGKILL'); } catch (_) {}
  }

  if (gimbalCommandTimer) {
    clearInterval(gimbalCommandTimer);
    gimbalCommandTimer = null;
  }

  if (gimbalStream) {
    try { gimbalStream.destroy(); } catch (_) {}
    gimbalStream = null;
  }

  if (gimbalReadStream) {
    try { gimbalReadStream.destroy(); } catch (_) {}
    gimbalReadStream = null;
  }

  try {
    telemetrySocket.close();
  } catch (error) {
    console.error(`[Shutdown] Telemetry socket close error: ${error.message}`);
  }

  try {
    commandSocket.close();
  } catch (error) {
    console.error(`[Shutdown] Command socket close error: ${error.message}`);
  }

  if (mantaBonjourService) {
    try { mantaBonjourService.stop(); } catch (_) {}
    mantaBonjourService = null;
  }
  if (bonjour) {
    try { bonjour.destroy(); } catch (_) {}
    bonjour = null;
  }

  httpServer.close(async () => {
    await recordingClosed;
    console.log('[Server] Closed');
    clearTimeout(forceExitTimer);
    process.exit(0);
  });
}

process.on('SIGINT', shutdown);
process.on('SIGTERM', shutdown);

export default app;

