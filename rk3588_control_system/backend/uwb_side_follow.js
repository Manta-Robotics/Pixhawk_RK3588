// Body-relative side references feed the same relative-IMU controller as rear
// following. Real UWB bearings remain untouched for measurement/coverage checks.
import { UwbFollowController, normalizeAngleDeg } from './uwb_follow.js';
import { holdForMissingUwb } from './uwb_loss_policy.js';
import { uwbMeasurementUntrusted, uwbObservationQuarantined, uwbRawProtection, uwbTargetIdentity } from './uwb_quality.js';

const RAD = Math.PI / 180;
const finite = value => typeof value === 'number' && Number.isFinite(value);
const clamp = (value, low, high) => Math.max(low, Math.min(high, value));
const MIN_RECOVERY_SPAN_MS = 180;
const MAX_TRACK_RECONNECT_MS = 5000;
const median = values => {
  const sorted = values.toSorted((a, b) => a - b);
  return (sorted[Math.floor((sorted.length - 1) / 2)] + sorted[Math.floor(sorted.length / 2)]) / 2;
};
export const FOLLOW_MODES = Object.freeze(['rear', 'left', 'right']);
export const SIDE_FOLLOW_DEFAULTS = Object.freeze({
  distance_m: 2, position_gain: 0.4, minimum_target_speed_mps: 0.2,
  motion_confirm_ms: 800, motion_window_ms: 1600, max_speed_mps: 0.8,
  angle_deg: 90, angle_tolerance_deg: 10,
});
export const SIDE_FOLLOW_BOUNDS = Object.freeze({
  distance_m: [0.5, 20], position_gain: [0.05, 1], minimum_target_speed_mps: [0.1, 1],
  motion_confirm_ms: [400, 3000], motion_window_ms: [800, 5000], max_speed_mps: [0.1, 2],
  angle_deg: [30, 90], angle_tolerance_deg: [1, 30],
});

export class UwbSideFollowController extends UwbFollowController {
  constructor(config = {}) {
    super({ ...config, execution_mode: 'relative_imu',
      gps_speed_closed_loop: { ...config.gps_speed_closed_loop, enabled: false } });
    this.options = { ...SIDE_FOLLOW_DEFAULTS, ...config.side_follow };
    this.config.sideFollow = this.options;
    this.receiverFovHalfDeg = config.side_receiver_fov_half_deg ?? 45;
    this.followMode = 'left';
    this.reset();
  }

  reset() {
    super.reset();
    this.history = [];
    this.lastSample = null;
    this.updatedAt = null;
    this.relativeVelocity = { x: 0, y: 0 };
    this.velocityEstimateReady = false;
    this.motionCandidateAt = null;
    this.motionConfirmed = false;
    this.recovery = null;
    this.lastPoweredSample = null;
    this.targetKey = null;
  }

  setMode(mode, distanceM = this.options.distance_m, angleDeg = this.options.angle_deg, angleToleranceDeg = this.options.angle_tolerance_deg) {
    if (!['left', 'right'].includes(mode)) throw new Error('invalid_side_follow_mode');
    const [low, high] = SIDE_FOLLOW_BOUNDS.distance_m;
    if (!finite(distanceM) || distanceM < low || distanceM > high
      || distanceM <= this.config.safetyDistanceM + 0.2) throw new Error('invalid_side_distance');
    for (const [value, key] of [[angleDeg, 'angle_deg'], [angleToleranceDeg, 'angle_tolerance_deg']]) {
      const [minimum, maximum] = SIDE_FOLLOW_BOUNDS[key];
      if (!finite(value) || value < minimum || value > maximum) throw new Error('invalid_side_angle');
    }
    this.followMode = mode;
    this.options.distance_m = distanceM;
    this.options.angle_deg = angleDeg;
    this.options.angle_tolerance_deg = angleToleranceDeg;
    this.reset();
  }

  referenceSettings() {
    return { sideDistanceM: this.options.distance_m, sideAngleDeg: this.options.angle_deg,
      sideAngleToleranceDeg: this.options.angle_tolerance_deg,
      desiredBearingDeg: (this.followMode === 'left' ? 1 : -1) * this.options.angle_deg };
  }

  coverage(uwb = {}) {
    const reported = (uwb.sensors || []).filter(sensor => !uwb.activeReceiverIds?.length
      || uwb.activeReceiverIds.includes(sensor.receiverId)).map(sensor => sensor.fovHalfDeg).filter(finite);
    return Math.min(this.receiverFovHalfDeg, ...reported);
  }

  preflight(input = {}) {
    const base = super.preflight({ ...input, targetEstimate: null });
    const result = { ...base, followMode: this.followMode, sideDistanceM: this.options.distance_m,
      controlMode: 'relative_manual', requiredFlightMode: 'MANUAL', relativeImuControl: true };
    if (!base.safe) return result;
    const reason = this.coverage(input.telemetry?.uwb) < this.options.angle_deg ? 'side_receiver_coverage_required' : null;
    return { ...result, safe: !reason, reason: reason || 'preflight_ok',
      navigationAvailable: false, navigationReason: 'uwb_imu_only' };
  }

  neutral(reason, extra = {}, safe = true) {
    if (!safe) this.reset();
    if (reason !== 'side_velocity_confirming') {
      this.motionCandidateAt = null;
      this.motionConfirmed = false;
      this.recovery = null;
      this.lastPoweredSample = null;
    }
    this.relativeImuControl.pause();
    this.relativeImuControl.cruise = 0;
    const measured = finite(extra.bearingDeg) && !['side_measurement_replayed',
      'side_measurement_untrusted', 'side_target_outside_coverage'].includes(reason);
    const bearingErrorDeg = measured ? normalizeAngleDeg(extra.bearingDeg - this.referenceSettings().desiredBearingDeg) : null;
    return { ...extra, safe, status: extra.status || (safe ? 'waiting_target' : 'stopped'), reason,
      followMode: this.followMode, sideDistanceM: this.options.distance_m,
      ...this.referenceSettings(), bearingDeg: measured ? extra.bearingDeg : null,
      bearingErrorDeg, angleWithinTolerance: measured && Math.abs(bearingErrorDeg) <= this.options.angle_tolerance_deg,
      trackingMethod: 'traditional', controlMode: 'relative_manual', requiredFlightMode: 'MANUAL',
      relativeImuControl: true, commandFrame: 'BODY_RELATIVE', pausePropulsion: extra.slewToNeutral !== true,
      gpsSpeedControlActive: false, gpsSpeedControlReason: 'side_uwb_only',
      absoluteSpeedObservable: false, measuredForwardSpeedMps: null,
      speedControlMode: 'uwb_relative',
      throttlePercent: 0, steeringDegrees: 0, forwardSpeedMps: null, desiredSpeedMps: null,
      yawRateDegS: 0, yawRateRadS: 0, velocityNed: null, targetVelocityNedMps: null };
  }

  startPositionRecovery(now) {
    const targetKey = this.targetKey;
    const anchor = this.lastPoweredSample;
    const recovery = this.recovery;
    this.reset();
    this.targetKey = targetKey;
    if (anchor && now - anchor.at <= MAX_TRACK_RECONNECT_MS) {
      this.lastPoweredSample = anchor;
      this.recovery = recovery ?? { first: null };
    }
  }

  waitForPosition(now, telemetry, connected, preflight) {
    const result = holdForMissingUwb({ enabled: true, result: preflight, telemetry, connected, now,
      controlMode: 'relative_manual', imuTimeoutMs: this.config.navigationTimeoutMs });
    if (!result.positionWaiting) return this.neutral(result.reason, result, false);
    this.startPositionRecovery(now);
    const u = telemetry.uwb || {};
    if (['suspect', 'rejected', 'quarantined', 'recovering'].includes(u.measurementStatus)
      || u.sensors?.some(uwbObservationQuarantined) || u.rejectionReason === 'guard_evidence_mismatch'
      || u.transport?.connected === false || uwbRawProtection(u, now, {
        safetyDistanceM: this.config.safetyDistanceM,
        uwbTimeoutMs: this.config.uwbTimeoutMs, receiverFovHalfDeg: this.coverage(u),
      })) {
      this.recovery = null;
      this.lastPoweredSample = null;
    }
    return { ...result, followMode: this.followMode, ...this.referenceSettings() };
  }

  observe(t, relative, hasTag) {
    const at = t.uwb.measurementUpdatedAt;
    let previous = this.lastSample;
    if (at === previous?.at) return this.velocityEstimateReady;
    if (previous && at < previous.at) {
      const identity = this.targetKey;
      this.reset();
      this.targetKey = identity;
      previous = null;
    } else if (previous && at - previous.at > this.config.uwbTimeoutMs) {
      this.startPositionRecovery(at);
      previous = null;
    }
    this.velocityEstimateReady = false;
    this.lastSample = { at, relative, distanceM: t.uwb.distanceM, azimuthDeg: t.uwb.azimuthDeg, hasTag };
    // IMU removes vessel rotation. Translation remains RELATIVE motion, which
    // feeds the original relative PI; it must never be called target groundspeed.
    this.history.push({ at, ...relative });
    const windowMs = Math.max(300, Math.min(this.config.uwbTimeoutMs, previous ? at - previous.at : 0));
    const historyMs = this.motionConfirmed ? windowMs : Math.max(windowMs, this.options.motion_window_ms);
    this.history = this.history.filter(point => at - point.at <= historyMs);
    const points = this.history.filter(point => at - point.at <= windowMs);
    if (points.length < 2 || at - points[0].at < 100) return false;
    const mean = points.reduce((sum, p) => ({ x: sum.x + p.x / points.length,
      y: sum.y + p.y / points.length, time: sum.time + (p.at - at) / 1000 / points.length }), { x: 0, y: 0, time: 0 });
    let denominator = 0, vx = 0, vy = 0;
    for (const p of points) {
      const dt = (p.at - at) / 1000 - mean.time;
      denominator += dt * dt; vx += dt * (p.x - mean.x); vy += dt * (p.y - mean.y);
    }
    const estimate = { x: vx / denominator, y: vy / denominator };
    const speed = Math.hypot(estimate.x, estimate.y);
    if (!finite(speed) || speed > (this.config.prediction.max_target_speed_mps ?? 3)) return false;
    this.relativeVelocity = estimate;
    this.velocityEstimateReady = true;
    return true;
  }

  confirmRecoveredMotion(now, minimumSpeed) {
    if (!this.recovery || now - this.lastPoweredSample.at > this.options.motion_window_ms) return false;
    const lastIndex = this.history.length - 1;
    if (lastIndex < 2) return false;
    const last = this.history[lastIndex];
    const firstIndex = this.history.findLastIndex((point, index) =>
      index <= lastIndex - 2 && last.at - point.at >= MIN_RECOVERY_SPAN_MS);
    if (firstIndex < 0) return false;
    const first = this.history[firstIndex];
    const middle = this.history[Math.floor((firstIndex + lastIndex) / 2)];
    const dx = last.x - first.x, dy = last.y - first.y;
    const movement = Math.hypot(dx, dy);
    if (movement === 0) return false;
    // Both independent increments must support motion in the same direction.
    const progresses = (before, after) => {
      const projected = ((after.x - before.x) * dx + (after.y - before.y) * dy) / movement;
      return projected + 1e-9 >= minimumSpeed * (after.at - before.at) / 1000;
    };
    return progresses(first, middle) && progresses(middle, last);
  }

  canResumeAtLimitedThrust(uwb, distanceM, uncertaintyM) {
    if (!this.recovery || uwb.measurementStatus !== 'trusted' || distanceM < this.options.distance_m) return false;
    const anchor = this.lastPoweredSample;
    const latest = this.lastSample;
    const gapMs = latest.at - anchor.at;
    if (gapMs <= 0) return false;
    const dx = latest.relative.x - anchor.relative.x, dy = latest.relative.y - anchor.relative.y;
    const shift = Math.hypot(dx, dy);
    const maxRelativeSpeed = this.config.prediction.max_target_speed_mps ?? 3;
    if (shift > uncertaintyM + maxRelativeSpeed * gapMs / 1000) return false;

    const first = this.recovery.first;
    if (!first || latest.at - first.at > 2 * this.config.uwbTimeoutMs) {
      if (gapMs <= MAX_TRACK_RECONNECT_MS) this.recovery.first = latest;
      return false;
    }
    const dtMs = latest.at - first.at;
    if (dtMs <= 0) return false;
    const stepX = latest.relative.x - first.relative.x, stepY = latest.relative.y - first.relative.y;
    const step = Math.hypot(stepX, stepY);
    if (step < uncertaintyM / 20 || step > uncertaintyM + maxRelativeSpeed * dtMs / 1000) return false;

    const firstShift = Math.hypot(first.relative.x - anchor.relative.x, first.relative.y - anchor.relative.y);
    const displaced = Math.min(firstShift, shift) > uncertaintyM + 1e-9;
    if (first.at - anchor.at <= this.options.motion_window_ms + this.config.uwbTimeoutMs) {
      // Similar pre-loss and post-loss positions can occur when the hull was
      // coasting alongside the target. Require two measured increases in range.
      const middle = this.history.find(point => point.at >= (first.at + latest.at) / 2 && point.at < latest.at);
      const middleRange = middle ? Math.hypot(middle.x, middle.y) : first.distanceM;
      return displaced || (dtMs >= MIN_RECOVERY_SPAN_MS && middleRange - first.distanceM >= uncertaintyM / 8
        && latest.distanceM - middleRange >= uncertaintyM / 8 && latest.distanceM - first.distanceM >= uncertaintyM / 2);
    }
    if (!displaced) return false;
    return (stepX * dx + stepY * dy) / shift >= uncertaintyM / 6;
  }

  motionConfirmationDelay(minimumSpeed, uncertaintyM) {
    const last = this.history.at(-1);
    // Leave room for averaging the end intervals while retaining the required
    // measurement span when a longer motion-history window is available.
    const span = Math.min(this.options.motion_window_ms, Math.ceil(this.options.motion_confirm_ms * 1.25));
    const first = this.history.findLastIndex((point, index) =>
      this.history.length - index >= 5 && last.at - point.at >= span);
    if (first < 0) return null;
    const points = this.history.slice(first);
    const anchors = Array.from({ length: 4 }, (_, index) => {
      const part = points.slice(Math.floor(index * points.length / 4), Math.floor((index + 1) * points.length / 4));
      return { at: median(part.map(point => point.at)), x: median(part.map(point => point.x)), y: median(part.map(point => point.y)) };
    });
    const start = anchors[0], end = anchors.at(-1);
    const dx = end.x - start.x, dy = end.y - start.y;
    const distance = Math.hypot(dx, dy);
    const elapsedMs = end.at - start.at;
    if (distance < minimumSpeed * elapsedMs / 1000) return null;
    // A single step can dominate the total displacement. Require sustained
    // progress across three time intervals before allowing the first thrust.
    const sustained = anchors.slice(1).every((after, index) => {
      const before = anchors[index];
      const progress = ((after.x - before.x) * dx + (after.y - before.y) * dy) / distance;
      return progress >= 0.8 * minimumSpeed * (after.at - before.at) / 1000 && progress <= 0.66 * distance;
    });
    if (!sustained) return null;
    const tolerance = Math.min(0.05, 0.35 * uncertaintyM);
    const linear = points.every(point => {
      const timeFraction = (point.at - start.at) / elapsedMs;
      return Math.hypot(point.x - start.x - timeFraction * dx, point.y - start.y - timeFraction * dy) <= tolerance;
    });
    return linear ? 0 : MIN_RECOVERY_SPAN_MS;
  }

  confirmMotion(now, uncertaintyM) {
    if (this.motionConfirmed) return true;
    const minimumSpeed = this.options.minimum_target_speed_mps;
    if (this.confirmRecoveredMotion(now, minimumSpeed)) {
      this.motionConfirmed = true;
    } else {
      const delayMs = this.motionConfirmationDelay(minimumSpeed, uncertaintyM);
      if (delayMs === null) {
        this.motionCandidateAt = null;
      } else {
        this.motionCandidateAt ??= this.lastSample.at;
        this.motionConfirmed = this.lastSample.at - this.motionCandidateAt >= delayMs;
      }
    }
    if (this.motionConfirmed) this.recovery = null;
    return this.motionConfirmed;
  }

  hasStoppingRoom(now, distanceM, uncertaintyM, relative, ageS) {
    const control = this.relativeImuControl;
    if (control.throttle <= 0) return false;
    const c = this.config;
    const last = this.lastPoweredSample;
    const range = last && now - last.at <= c.uwbTimeoutMs ? Math.min(distanceM, last.distanceM) : distanceM;
    const radialSpeed = (relative.x * this.relativeVelocity.x + relative.y * this.relativeVelocity.y) / distanceM;
    const closingSpeed = Math.max(this.options.max_speed_mps, -radialSpeed, -control.rangeRate);
    const motor = Math.min(c.relativeThrottleLimitPercent, control.throttle + Math.abs(control.steering) * 100 / 45);
    const rampS = motor / c.throttleDecelPercentS;
    const deceleration = Math.max(0.05, c.prediction.braking_deceleration_mps2 ?? 0.3);
    const stoppingRoom = closingSpeed * (ageS + this.stepS + rampS) + closingSpeed ** 2 / (2 * deceleration);
    return range > c.safetyDistanceM + uncertaintyM + stoppingRoom;
  }

  trackApplied(throttle, steering = 0) {
    this.relativeImuControl.throttle = throttle;
    this.relativeImuControl.steering = steering;
    if (throttle > 0 && this.motionConfirmed && this.velocityEstimateReady && this.lastSample?.hasTag) {
      this.lastPoweredSample = this.lastSample;
    }
  }

  update({ now = Date.now(), telemetry: t = {}, connected = false } = {}) {
    const preflight = this.preflight({ now, telemetry: t, connected });
    if (t.uwb?.rejectionReason === 'target_identity_changed') return this.neutral('target_identity_changed', {}, false);
    if (preflight.reason === 'uwb_stale') return this.waitForPosition(now, t, connected, preflight);
    if (!preflight.safe) return this.neutral(preflight.reason, preflight, false);
    this.stepS = this.updatedAt === null ? 0.1 : clamp((now - this.updatedAt) / 1000, 0, 0.25);
    this.updatedAt = now;
    const u = t.uwb;
    const selected = (u.sensors || []).filter(sensor => !u.activeReceiverIds?.length || u.activeReceiverIds.includes(sensor.receiverId));
    if (uwbMeasurementUntrusted(u)) return this.neutral('side_measurement_untrusted');
    const key = uwbTargetIdentity(u);
    if (this.targetKey !== null && key !== this.targetKey) return this.neutral('target_identity_changed', {}, false);
    this.targetKey = key;
    const c = this.config, distanceM = preflight.distanceM;
    const bearingDeg = normalizeAngleDeg(preflight.azimuthDeg * c.bearingSign * c.bearingScale + c.bearingOffsetDeg);
    const relativeBodyM = { x: distanceM * Math.cos(bearingDeg * RAD), y: distanceM * Math.sin(bearingDeg * RAD) };
    const uncertaintyM = Math.max(c.prediction.measurement_noise_m ?? 0.12,
      ...selected.map(sensor => finite(sensor.filterUncertaintyM) ? sensor.filterUncertaintyM : 0));
    const base = { ...preflight, distanceM, bearingDeg, relativeBodyM, uncertaintyM };
    const rawGuard = uwbRawProtection(u, now, { safetyDistanceM: c.safetyDistanceM,
      uwbTimeoutMs: c.uwbTimeoutMs, receiverFovHalfDeg: this.coverage(u) });
    if (rawGuard) return this.neutral(rawGuard, { ...base,
      ...(rawGuard === 'holding_distance' ? { status: 'holding', holdingDistanceM: c.safetyDistanceM } : {}) });
    if (distanceM <= c.safetyDistanceM + uncertaintyM)
      return this.neutral('holding_distance', { ...base, status: 'holding', holdingDistanceM: c.safetyDistanceM + uncertaintyM });
    const receiverBearing = normalizeAngleDeg(u.azimuthDeg * c.bearingSign * c.bearingScale + c.bearingOffsetDeg);
    if (Math.max(Math.abs(receiverBearing), Math.abs(bearingDeg)) > this.coverage(u))
      return this.neutral('side_target_outside_coverage', base);
    const ageS = (now - u.measurementUpdatedAt) / 1000;
    if (this.recovery && u.measurementUpdatedAt <= this.lastPoweredSample.at)
      return this.neutral('side_measurement_replayed', base);
    const repeated = this.lastSample?.at === u.measurementUpdatedAt;
    if (repeated && (Math.abs(this.lastSample.distanceM - u.distanceM) > 1e-5
      || Math.abs(normalizeAngleDeg(this.lastSample.azimuthDeg - u.azimuthDeg)) > 1e-5))
      return this.neutral('side_measurement_replayed', base);
    const acquisitionYaw = (t.attitude.yaw + preflight.measuredYawRateDegS * (u.measurementUpdatedAt - t.attitude.updatedAt) / 1000) * RAD;
    const relative = repeated ? this.lastSample.relative
      : { x: relativeBodyM.x * Math.cos(acquisitionYaw) - relativeBodyM.y * Math.sin(acquisitionYaw),
        y: relativeBodyM.x * Math.sin(acquisitionYaw) + relativeBodyM.y * Math.cos(acquisitionYaw) };
    const observed = this.observe(t, relative, selected.some(sensor => sensor.tagId != null));
    if (!observed) this.motionCandidateAt = null;
    const slewToNeutral = this.hasStoppingRoom(now, distanceM, uncertaintyM, relative, ageS);
    if (!observed && !this.recovery) return this.neutral('side_velocity_confirming', { ...base, slewToNeutral });
    const relativeVelocity = observed ? this.relativeVelocity : { x: 0, y: 0 };
    const yaw = t.attitude.yaw * RAD, cos = Math.cos(yaw), sin = Math.sin(yaw);
    const r = { x: relative.x + relativeVelocity.x * ageS,
      y: relative.y + relativeVelocity.y * ageS };
    const settings = this.referenceSettings();
    const relativeVelocityBodyMps = { x: relativeVelocity.x * cos + relativeVelocity.y * sin,
      y: -relativeVelocity.x * sin + relativeVelocity.y * cos };
    const currentBody = { x: r.x * cos + r.y * sin, y: -r.x * sin + r.y * cos };
    // The shared actuator chain is forward-only. Do not advertise successful
    // tracking while demanding an impossible reverse correction from rest.
    if (settings.sideAngleDeg < 90 && this.relativeImuControl.throttle < .01
      && currentBody.x < settings.sideDistanceM * Math.cos(settings.desiredBearingDeg * RAD) - c.rangeDeadbandM
      && relativeVelocityBodyMps.x <= .01)
      return this.neutral('side_target_behind_reference', base);
    const confirmed = observed && this.confirmMotion(now, uncertaintyM);
    const limitedRecovery = !confirmed && this.canResumeAtLimitedThrust(u, distanceM, uncertaintyM);
    if (!confirmed && !limitedRecovery) return this.neutral('side_velocity_confirming', { ...base, slewToNeutral });
    const speedLimit = limitedRecovery ? Math.min(this.options.max_speed_mps, c.prediction.max_speed_mps ?? 0.35, 0.35) : this.options.max_speed_mps;
    const result = super.update({ now, telemetry: t, connected, followReference: {
      bearingDeg: settings.desiredBearingDeg, angleToleranceDeg: settings.sideAngleToleranceDeg,
      distanceM: settings.sideDistanceM, maxSpeedMps: speedLimit,
      positionGain: this.options.position_gain, uncertaintyM,
      relativeBodyM: currentBody, relativeVelocityBodyMps,
    } });
    if (!result.safe) return this.neutral(result.reason, base, false);
    if (limitedRecovery && result.reason === 'side_tracking') {
      result.status = 'recovering';
      result.reason = 'side_reacquiring';
      result.throttlePercent = Math.min(result.throttlePercent, c.prediction.max_throttle_percent ?? 15, 15);
    }
    const bearingErrorDeg = normalizeAngleDeg(bearingDeg - settings.desiredBearingDeg);
    return { ...base, ...result, ...settings, bearingErrorDeg,
      slewToNeutral: slewToNeutral && ['side_tracking', 'side_reacquiring'].includes(result.reason),
      angleWithinTolerance: Math.abs(bearingErrorDeg) <= settings.sideAngleToleranceDeg,
      trackingMethod: 'traditional', followMode: this.followMode,
      relativeVelocityNedMps: { ...relativeVelocity }, targetVelocityNedMps: null };
  }
}
