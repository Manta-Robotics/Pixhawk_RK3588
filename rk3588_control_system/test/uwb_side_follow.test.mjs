import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import vm from 'node:vm';
import { UwbSideFollowController } from '../backend/uwb_side_follow.js';
import { validateSystemConfig } from '../scripts/validate_config.mjs';

const RAD = Math.PI / 180;
const config = { execution_mode: 'relative_imu', bearing_sign: 1, bearing_scale: 1, bearing_offset_deg: 0,
  safety_distance_m: 0.3, following_distance_m: 0.5, max_speed_mps: 2, commissioning_mode: false,
  relative_throttle_limit_percent: 70, relative_steering_limit_deg: 18, max_yaw_rate_deg_s: 14,
  side_receiver_fov_half_deg: 110, gps_speed_closed_loop: { enabled: true, acquire_ms: 1000 },
  side_follow: { distance_m: 2 }, prediction: { measurement_noise_m: 0.05 } };

function packet(at, { boat = { x: 0, y: 0 }, target = { x: 4, y: 0 }, vx = 0, vy = 0, yaw = 0, rate = 0 } = {}) {
  const x = target.x - boat.x, y = target.y - boat.y;
  return { armed: true, flightMode: 'MANUAL', pilotSteering: { type: 0, ready: true },
    gps: { fixType: 3, updatedAt: at }, position: { updatedAt: at }, ekf: { healthy: true, updatedAt: at },
    velocity: { vx, vy, updatedAt: at }, attitude: { yaw, yawRateDegS: rate, updatedAt: at },
    uwb: { online: true, fresh: true, distanceM: Math.hypot(x, y),
      azimuthDeg: Math.atan2(y, x) / RAD - yaw, measurementUpdatedAt: at,
      measurementStatus: 'trusted', activeReceiverIds: [1], sensors: [{ receiverId: 1, tagId: 42, valid: true }] } };
}
function run(mode = 'left', heading = 0) {
  const c = new UwbSideFollowController(config); c.setMode(mode);
  let result;
  for (let i = 0; i <= 40; i++) {
    const at = 10000 + i * 100, s = i * 0.04;
    const t = packet(at, { target: { x: (4 + s) * Math.cos(heading), y: (4 + s) * Math.sin(heading) }, yaw: heading / RAD });
    result = c.update({ now: at, telemetry: t, connected: true });
  }
  return { c, result };
}

const testConfig = {
  ...config, bearing_sign: -1, bearing_scale: 1, bearing_offset_deg: 0,
  uwb_timeout_ms: 450, relative_throttle_accel_percent_s: 30, relative_throttle_decel_percent_s: 45,
  side_receiver_fov_half_deg: 90, prediction: { measurement_noise_m: 0.12 },
};

function boardController(mode) {
  const controller = new UwbSideFollowController(testConfig);
  controller.setMode(mode);
  return controller;
}

function boardPacket(at, target) {
  const telemetry = packet(at, { target });
  telemetry.uwb.azimuthDeg *= testConfig.bearing_sign;
  return telemetry;
}

test('side follow starts neutral with a stationary target directly ahead, in both side modes', () => {
  for (const mode of ['left', 'right']) {
    const controller = boardController(mode);
    for (let at = 10000; at <= 13000; at += 100) {
      const result = controller.update({ now: at, connected: true, telemetry: boardPacket(at, { x: 4, y: 0 }) });
      assert.equal(result.throttlePercent, 0, `${mode} at ${at}: ${result.reason}`);
      assert.equal(result.steeringDegrees, 0, `${mode} at ${at}: ${result.reason}`);
      assert.equal(result.pausePropulsion, true);
    }
  }
});

test('stationary UWB jitter and a warmup bias step cannot qualify target motion', () => {
  const c = boardController('left');
  const observations = [[3.89,-1],[3.91,-1],[3.87,-3],[3.89,-3],[3.88,-2],[3.91,-2],[3.90,0],[3.90,0],
    [3.92,-3],[3.93,-2],[3.90,-2],[3.89,0],[3.89,-2],[3.89,-1],[3.92,-3],[3.90,-1],[3.88,2],
    [3.93,-1],[3.87,-3],[3.90,-2],[3.90,-4],[3.89,-2],[3.92,-2],[3.88,0],[3.87,0],[3.89,-3],
    [3.91,-3],[3.91,-3],[3.90,-1],[3.89,-1],[4.03,-4],[4.02,-6],[4.03,-6],[4.02,-5],[4.02,-4]];
  for (const [index, [distance, bearing]] of observations.entries()) {
    const now = 10000 + 100 * index;
    const telemetry = boardPacket(now, { x: distance, y: 0 });
    const { bearingScale, bearingSign, bearingOffsetDeg } = c.config;
    telemetry.uwb.azimuthDeg = (bearing - bearingOffsetDeg) / (bearingScale * bearingSign);
    const result = c.update({ now, telemetry, connected: true });
    assert.equal(result.throttlePercent, 0, `${index / 10}s: ${result.reason}`);
  }
});

test('consistent movement qualifies before a sparse but fresh UWB stream pauses', () => {
  for (const mode of ['left', 'right']) {
    const c = boardController(mode);
    const stamps = [12349, 12374, 12548, 12649, 12749, 12849, 12949, 13049, 13149, 13249, 13348, 13399];
    let result;
    for (const [index, stamp] of stamps.entries()) {
      const now = 12400 + index * 100;
      const telemetry = boardPacket(now, { x: 4.96 + index * 0.04, y: 0 });
      telemetry.uwb.measurementUpdatedAt = stamp;
      result = c.update({ now, telemetry, connected: true });
    }
    assert.equal(result.reason, 'side_tracking');
    assert.ok(result.throttlePercent > 0);
  }
});

test('side follow rejects one position step and acquires both sides after sustained target movement', () => {
  for (const mode of ['left', 'right']) {
    const controller = boardController(mode);
    for (let i = 0; i <= 24; i += 1) {
      const at = 10000 + i * 100;
      const result = controller.update({ now: at, connected: true,
        telemetry: boardPacket(at, { x: i < 12 ? 4 : 4.2, y: 0 }) });
      assert.equal(result.pausePropulsion, true, `${mode} at ${at}: ${result.reason}`);
    }
    let result;
    for (let i = 1; i <= 20; i += 1) {
      const at = 12400 + i * 100;
      result = controller.update({ now: at, connected: true,
        telemetry: boardPacket(at, { x: 4.2 + i * 0.04, y: 0 }) });
      if (i * 100 < controller.options.motion_confirm_ms) assert.equal(result.pausePropulsion, true, `${mode} after ${i * 100}ms`);
    }
    assert.equal(result.reason, 'side_tracking');
    assert.ok(result.throttlePercent > 0);
    assert.equal(Math.sign(result.steeringDegrees), mode === 'left' ? -1 : 1);
  }
});

test('a measurement interruption requires new motion before side propulsion can resume', () => {
  const controller = boardController('left');
  let result;
  for (let i = 0; i <= 20; i += 1) {
    const at = 10000 + i * 100;
    result = controller.update({ now: at, connected: true,
      telemetry: boardPacket(at, { x: 4 + i * 0.04, y: 0 }) });
  }
  assert.equal(result.reason, 'side_tracking');

  const interrupted = boardPacket(12100, { x: 4.8, y: 0 });
  interrupted.uwb.measurementStatus = 'suspect';
  assert.equal(controller.update({ now: 12100, connected: true, telemetry: interrupted }).reason,
    'side_measurement_untrusted');

  for (let at = 12200; at <= 14000; at += 100) {
    result = controller.update({ now: at, connected: true, telemetry: boardPacket(at, { x: 4.8, y: 0 }) });
    assert.equal(result.pausePropulsion, true);
    assert.equal(result.throttlePercent, 0);
    assert.equal(result.steeringDegrees, 0);
  }
});

function recoveryTrial(mode = 'left') {
  const controller = boardController(mode);
  const update = (at, x, change = () => {}) => {
    const telemetry = boardPacket(at, { x, y: 0 });
    change(telemetry);
    const result = controller.update({ now: at, telemetry, connected: true });
    controller.trackApplied(result.throttlePercent, result.steeringDegrees);
    return result;
  };
  let result;
  for (let i = 0; i <= 20; i++) result = update(10000 + i * 100, 4 + i * 0.04);
  assert.ok(result.throttlePercent > 0, result.reason);
  for (const at of [12500, 12600]) {
    result = update(at, 4.8, t => Object.assign(t.uwb, { fresh: false, measurementUpdatedAt: 12000 }));
    assert.equal(result.throttlePercent, 0);
    assert.equal(result.steeringDegrees, 0);
  }
  return { update, controller };
}

test('a short UWB loss resumes both sides on three fresh moving positions with a ramp from neutral', () => {
  for (const mode of ['left', 'right']) {
    const { update } = recoveryTrial(mode);
    assert.equal(update(12700, 5.08).throttlePercent, 0);
    assert.equal(update(12800, 5.08, t => { t.uwb.measurementUpdatedAt = 12700; }).throttlePercent, 0);
    const limited = update(12900, 5.16);
    assert.equal(limited.reason, 'side_reacquiring');
    assert.ok(limited.throttlePercent > 0 && limited.throttlePercent <= 3);
    const resumed = update(13000, 5.2);
    assert.equal(resumed.reason, 'side_tracking');
    assert.ok(resumed.throttlePercent > 0 && resumed.throttlePercent <= limited.throttlePercent + 3, resumed.throttlePercent);
  }
});

test('the recovery window also works at the supported 20 Hz control rate', () => {
  const { update } = recoveryTrial();
  assert.equal(update(12700, 5.08).throttlePercent, 0);
  for (let i = 1; i < 4; i++) assert.equal(update(12700 + 50 * i, 5.08 + 0.02 * i).reason, 'side_reacquiring');
  assert.equal(update(12900, 5.16).reason, 'side_tracking');
});

test('an established following session can resume at limited thrust with two consistent positions', () => {
  for (const [firstAt, firstX, secondX] of [[12700, 5.08, 5.09], [15800, 6.3, 6.34]]) {
    const { update } = recoveryTrial();
    assert.equal(update(firstAt, firstX).throttlePercent, 0);
    const result = update(firstAt + 100, secondX);
    assert.ok(result.throttlePercent > 0 && result.throttlePercent <= 3, result.reason);
    assert.equal(update(firstAt + 600, secondX, t => {
      t.uwb.measurementUpdatedAt = firstAt + 100;
    }).throttlePercent, 0);
  }
});

test('a short UWB loss with a stationary target or a single position jump stays neutral', () => {
  for (const offsets of [[0, 0, 0, 0, 0, 0], [0, 0.12, 0.12, 0.12, 0.12, 0.12], [0, 0.6, 0.6, 0.6, 0.6, 0.6]]) {
    const { update } = recoveryTrial();
    for (const [i, dx] of offsets.entries()) {
      const result = update(12700 + 100 * i, 4.8 + dx);
      assert.equal(result.throttlePercent, 0, result.reason);
      assert.equal(result.steeringDegrees, 0, result.reason);
    }
  }
});

test('recent tracking can restart at limited thrust after two small successive increases in range', () => {
  const { update } = recoveryTrial();
  assert.equal(update(12700, 4.81).throttlePercent, 0);
  assert.equal(update(12900, 4.83).throttlePercent, 0);
  const result = update(13100, 4.88);
  assert.equal(result.reason, 'side_reacquiring');
  assert.ok(result.throttlePercent > 0 && result.throttlePercent <= 3);
  const tooClose = update(13200, 0.35);
  assert.equal(tooClose.reason, 'holding_distance');
  assert.equal(tooClose.throttlePercent, 0);
});

test('an expired gap, manual reset, or a close measurement requires normal motion acquisition', () => {
  for (const [start, invalidate] of [
    [17800, () => {}],
    [12700, ({ controller }) => controller.reset()],
    [12800, ({ update }) => assert.equal(update(12700, 0.35).throttlePercent, 0)],
    [12800, ({ update }) => assert.equal(update(12700, 5.08, t => { t.uwb.measurementStatus = 'suspect'; }).throttlePercent, 0)],
  ]) {
    const trial = recoveryTrial();
    invalidate(trial);
    for (let i = 0; i <= 6; i++) {
      const result = trial.update(start + 100 * i, 5.5 + i * 0.04);
      assert.equal(result.throttlePercent, 0, result.reason);
    }
  }
});

test('a different UWB tag cannot inherit the side-follow recovery state', () => {
  const { update } = recoveryTrial();
  const result = update(12700, 5.08, t => { t.uwb.sensors[0].tagId = 43; });
  assert.equal(result.reason, 'target_identity_changed');
  assert.equal(result.throttlePercent, 0);
});

test('left/right body bearing references and steering mirror and rotate with the boat', () => {
  const left = run('left').result, right = run('right').result;
  assert.equal(left.reason, 'side_tracking'); assert.equal(right.reason, 'side_tracking');
  assert.equal(left.desiredBearingDeg, 90); assert.equal(right.desiredBearingDeg, -90);
  assert.ok(left.steeringDegrees < 0); assert.ok(right.steeringDegrees > 0);
  assert.ok(Math.abs(left.desiredSpeedMps - right.desiredSpeedMps) < 1e-10);
  const east = run('left', Math.PI / 2).result;
  assert.equal(east.desiredBearingDeg, 90);
  assert.ok(Math.abs(east.steeringDegrees - left.steeringDegrees) < 1e-8);
});

test('co-moving vessels have zero UWB-relative velocity and rotation cannot invent relative motion', () => {
  const c = new UwbSideFollowController(config);
  let result;
  for (let i = 0; i <= 30; i++) {
    const at = 10000 + i * 100;
    result = c.update({ now: at, connected: true, telemetry: packet(at, {
      boat: { x: i * 0.04, y: 0 }, target: { x: 4 + i * 0.04, y: 0 }, vx: 0.4, yaw: i * 0.5, rate: 5,
    }) });
  }
  assert.ok(Math.abs(c.relativeVelocity.x) < 1e-8);
  assert.ok(Math.abs(c.relativeVelocity.y) < 1e-8);
  assert.equal(result.targetVelocityNedMps, null);
});

test('a target that stops has no sustained velocity feed-forward and does not require direction acquisition', () => {
  const { c } = run();
  for (let i = 1; i <= 30; i++) c.update({ now: 14000 + i * 100, connected: true,
    telemetry: packet(14000 + i * 100, { target: { x: 5.6, y: 0 } }) });
  assert.deepEqual(c.relativeVelocity, { x: 0, y: 0 });
  const unknown = new UwbSideFollowController(config);
  for (let i = 0; i < 40; i++) {
    const r = unknown.update({ now: 10000 + i * 100, connected: true, telemetry: packet(10000 + i * 100, { target: { x: 0, y: 2 } }) });
    assert.notEqual(r.reason, 'side_direction_unavailable'); assert.equal(r.throttlePercent, 0);
  }
});

test('repeated and replayed observations do not acquire or retain a false direction', () => {
  const c = new UwbSideFollowController(config), t = packet(10000);
  for (let now = 10000; now <= 10400; now += 100) {
    t.attitude.updatedAt = now; t.gps.updatedAt = now; t.position.updatedAt = now;
    t.velocity.updatedAt = now; t.ekf.updatedAt = now;
    assert.equal(c.update({ now, connected: true, telemetry: t }).throttlePercent, 0);
  }
  assert.equal(c.history.length, 1);
  t.uwb.distanceM += 0.1;
  assert.equal(c.update({ now: 10400, connected: true, telemetry: t }).reason, 'side_measurement_replayed');
  assert.equal(c.history.length, 1);
});

test('bad attitude, UWB loss, quarantine and close range neutralize outputs', () => {
  for (const change of [t => { t.attitude.updatedAt = 1; },
    t => { t.uwb.fresh = false; }, t => { t.uwb.measurementStatus = 'suspect'; },
    t => { t.uwb.sensors[0].occlusionDiagnostics = { state: 'quarantined' }; },
    t => { Object.assign(t.uwb.sensors[0], { rawDistanceM: 0.2, rawDistanceUpdatedAt: 14100 }); },
    t => { t.uwb.distanceM = 0.31; }, t => { t.uwb.azimuthDeg = 120; }]) {
    const { c } = run(); const t = packet(14100, { target: { x: 5.64, y: 0 } }); change(t);
    const r = c.update({ now: 14100, connected: true, telemetry: t });
    assert.equal(r.throttlePercent, 0, r.reason); assert.equal(r.steeringDegrees, 0, r.reason);
    assert.equal(r.pausePropulsion, true);
  }
  const narrow = new UwbSideFollowController({ ...config, side_receiver_fov_half_deg: 70 });
  assert.equal(narrow.preflight({ now: 10000, telemetry: packet(10000), connected: true }).reason, 'side_receiver_coverage_required');
});

test('target changes stop the session; measurement clock changes restart direction acquisition', () => {
  const { c } = run(), changed = packet(14100, { target: { x: 5.64, y: 0 } });
  changed.uwb.sensors[0].tagId = 43;
  assert.equal(c.update({ now: 14100, connected: true, telemetry: changed }).reason, 'target_identity_changed');
  assert.equal(c.history.length, 0);
  const { c: replay } = run(), t = packet(14100, { target: { x: 5.64, y: 0 } });
  t.uwb.measurementUpdatedAt = 13900;
  const r = replay.update({ now: 14100, connected: true, telemetry: t });
  assert.equal(r.throttlePercent, 0); assert.equal(replay.history.length, 1);
});

test('invalid side modes, distances and configuration are rejected', () => {
  const c = new UwbSideFollowController(config);
  assert.throws(() => c.setMode('orbit'), /mode/);
  for (const d of [NaN, null, '2', -1, 0.2, 25]) assert.throws(() => c.setMode('left', d), /distance/);
  const system = JSON.parse(fs.readFileSync(new URL('../config/system.config.json', import.meta.url)));
  for (const patch of [{ distance_m: -1 }, { position_gain: null }, { motion_confirm_ms: 2000, motion_window_ms: 1000 },
    { angle_deg: 100 }, { angle_deg: '90' }, { angle_tolerance_deg: 0 }]) {
    const copy = structuredClone(system); Object.assign(copy.uwb_follow.side_follow, patch);
    assert.ok(validateSystemConfig(copy).some(error => error.includes('side_follow')));
  }
});

test('closed-loop left/right followers converge behind a moving target with finite surge and yaw response', () => {
  for (const mode of ['left', 'right']) {
    const c = new UwbSideFollowController(config); c.setMode(mode);
    let x = 0, y = 0, yaw = 0, speed = 0, turn = 0, minimumRange = Infinity;
    const tail = [];
    for (let i = 0; i < 1800; i++) {
      const at = 10000 + 100 * i, target = { x: 4 + 0.04 * i, y: 0 };
      const r = c.update({ now: at, connected: true, telemetry: packet(at, {
        boat: { x, y }, target, vx: speed * Math.cos(yaw * RAD), vy: speed * Math.sin(yaw * RAD), yaw, rate: turn,
      }) });
      const steering = clamp(r.steeringDegrees, -0.36 * r.throttlePercent, 0.36 * r.throttlePercent);
      c.trackApplied(r.throttlePercent, steering);
      speed += clamp(r.throttlePercent / 70 * 2 - speed, -0.03, 0.03);
      turn += clamp(steering / 18 * 14 - turn, -2, 2);
      yaw += turn * 0.1; x += speed * Math.cos(yaw * RAD) * 0.1; y += speed * Math.sin(yaw * RAD) * 0.1;
      minimumRange = Math.min(minimumRange, Math.hypot(target.x - x, target.y - y));
      if (i > 1600) tail.push(Math.hypot(x - target.x, y - (mode === 'left' ? -2 : 2)));
    }
    assert.ok(minimumRange > 0.35, `${mode}: minimum separation ${minimumRange}`);
    assert.ok(tail.reduce((a, b) => a + b, 0) / tail.length < 0.5,
      `${mode}: final error ${tail.at(-1)}, boat ${x},${y}, yaw ${yaw}`);
  }
});
function clamp(value, low, high) { return Math.max(low, Math.min(high, value)); }

test('side guidance uses the fused bearing while the radio field-of-view guard uses the receiver bearing', () => {
  const controller = new UwbSideFollowController(config);
  controller.setMode('right');
  let result;
  for (let i = 0; i <= 40; ++i) {
    const now = 10000 + i * 100;
    const t = packet(now, {target: {x: 4 + i * 0.04, y: 0}});
    t.uwb.followBearingDeg = 10;
    result = controller.update({now, telemetry: t, connected: true});
  }
  assert.equal(result.reason, 'side_tracking');
  assert.equal(result.bearingDeg, 10);
  assert.ok(result.relativeBodyM.y > 0);
  const uncovered = packet(14200);
  Object.assign(uncovered.uwb, {azimuthDeg: 115, followBearingDeg: 105});
  result = controller.update({now: 14200, telemetry: uncovered, connected: true});
  assert.equal(result.reason, 'side_target_outside_coverage');
  assert.equal(result.throttlePercent, 0);
});

test('live and preview transports preserve selected side and distance through start/stop', async () => {
  const source = fs.readFileSync(new URL('../frontend/js/manta-app-transport.js', import.meta.url), 'utf8');
  const calls = [], scope = { window: {}, console, Date, performance, AbortController,
    setTimeout, clearTimeout, setInterval, clearInterval,
    fetch: async (url, options) => { calls.push({ url, options }); return { ok: true, json: async () => ({ success: true, state: { followMode: 'left' } }) }; } };
  vm.runInNewContext(source, scope);
  const live = scope.window.MantaAppTransport.create('live');
  await live.setUwbFollowMode('left', 3);
  assert.equal(calls[0].url, '/api/uwb-follow/mode');
  assert.deepEqual(JSON.parse(calls[0].options.body), { mode: 'left', distanceM: 3 });
  assert.equal(calls[0].options.credentials, 'same-origin');
  const mock = scope.window.MantaAppTransport.create('mock');
  await mock.setUwbFollowMode('right', 2.5);
  assert.equal((await mock.startUwbFollow()).state.followMode, 'right');
  assert.equal((await mock.stopUwbFollow()).state.sideDistanceM, 2.5);
});
