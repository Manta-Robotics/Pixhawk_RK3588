import test from 'node:test';
import assert from 'node:assert/strict';
import { UwbSideFollowController } from '../backend/uwb_side_follow.js';

const RAD = Math.PI / 180;
const clamp = (x, a, b) => Math.max(a, Math.min(b, x));
const wrap = x => ((x + 180) % 360 + 360) % 360 - 180;
const config = {
  execution_mode: 'relative_imu', controller_profile: 'traditional_fast',
  bearing_sign: 1, bearing_scale: 1, bearing_offset_deg: 0,
  safety_distance_m: 0.3, following_distance_m: 0.5, max_speed_mps: 2,
  commissioning_mode: false, side_receiver_fov_half_deg: 120,
  relative_throttle_limit_percent: 70, relative_steering_limit_deg: 18,
  max_yaw_rate_deg_s: 14, gps_speed_closed_loop: { enabled: true, acquire_ms: 0 },
  prediction: { measurement_noise_m: 0.05 }, side_follow: { distance_m: 2 },
};
function packet(at, { x = 0, y = 0, yaw = 0, speed = 0, turn = 0,
  targetX = 0, targetY = 2 } = {}) {
  const dx = targetX - x, dy = targetY - y;
  return {
    armed: true, flightMode: 'MANUAL', pilotSteering: { ready: true, type: 0 },
    gps: { fixType: 3, updatedAt: at }, position: { updatedAt: at },
    ekf: { healthy: true, updatedAt: at },
    velocity: { vx: speed * Math.cos(yaw * RAD), vy: speed * Math.sin(yaw * RAD), updatedAt: at },
    attitude: { yaw, yawRateDegS: turn, updatedAt: at },
    uwb: { online: true, fresh: true, measurementStatus: 'trusted',
      distanceM: Math.hypot(dx, dy), azimuthDeg: wrap(Math.atan2(dy, dx) / RAD - yaw),
      measurementUpdatedAt: at, activeReceiverIds: [1],
      sensors: [{ receiverId: 1, tagId: 42, valid: true }] },
  };
}
function tick(c, at, data) { return c.update({ now: at, telemetry: packet(at, data), connected: true }); }

function acquire(c, targetX, targetY) {
  let result;
  for (let i = 0; i <= 11; i++) {
    result = tick(c, 10000 + i * 100, { targetX: targetX + (11 - i) * 0.04, targetY });
  }
  assert.equal(result.reason, 'side_tracking');
}

test('side reference is a configurable signed body bearing, acquired without target motion', () => {
  for (const [mode, bearing] of [['left', 90], ['right', -90]]) {
    const c = new UwbSideFollowController(config); c.setMode(mode);
    let result;
    for (let i = 0; i < 20; i++) result = tick(c, 10000 + i * 100, { targetY: mode === 'left' ? 2 : -2 });
    assert.equal(result.desiredBearingDeg, bearing);
    assert.ok(Math.abs(result.bearingErrorDeg) < 1e-8);
    assert.equal(result.angleWithinTolerance, true);
    assert.equal(result.sideAngleToleranceDeg, 10);
    assert.equal(result.throttlePercent, 0, 'stationary target at the reference must not drive');
    assert.equal(result.steeringDegrees, 0);
  }
});

test('90 degree target bearing does not invoke the rear forward-facing stop or a cos denominator', () => {
  const c = new UwbSideFollowController(config); c.setMode('left');
  acquire(c, 0, 2);
  let result;
  for (let i = 0; i < 30; i++) result = tick(c, 11200 + i * 100, {
    x: i * 0.04, speed: 0.4, targetX: i * 0.04, targetY: 2,
  });
  assert.equal(result.reason, 'side_tracking');
  assert.equal(result.desiredSpeedMps, null, 'absolute speed is not observable from a constant relative position');
  assert.equal(result.gpsSpeedControlActive, false);
  assert.equal(result.absoluteSpeedObservable, false);
  assert.ok(Math.abs(result.steeringDegrees) < 1e-6);
  assert.equal(result.speedLimitMps, 0.8);
});

test('a stopped target at the side reference clears previously accumulated cruise thrust', () => {
  const c = new UwbSideFollowController(config); c.setMode('left');
  for (let i = 0; i < 30; i++) tick(c, 10000 + i * 100, { targetX: i * 0.04 });
  let result;
  for (let i = 0; i < 50; i++) result = tick(c, 13000 + i * 100, { x: 1.16, targetX: 1.16 });
  assert.equal(result.desiredSpeedMps, null);
  assert.equal(result.throttlePercent, 0);
});

test('angle edits validate atomically and use body bearing rather than target ground direction', () => {
  const c = new UwbSideFollowController(config); c.setMode('left', 3, 75, 6);
  const data = { targetX: 3 * Math.cos(75 * RAD), targetY: 3 * Math.sin(75 * RAD) };
  tick(c, 10000, data); const result = tick(c, 10100, data);
  assert.equal(result.desiredBearingDeg, 75);
  assert.equal(result.sideAngleDeg, 75);
  assert.equal(result.sideAngleToleranceDeg, 6);
  assert.ok(Math.abs(result.bearingErrorDeg) < 1e-8);
  assert.equal(result.angleWithinTolerance, true);
  for (const args of [[3, NaN, 6], [3, 100, 6], [3, 75, 0], [3, '75', 6]]) {
    assert.throws(() => c.setMode('right', ...args), /angle/);
    assert.equal(c.followMode, 'left');
    assert.equal(c.options.angle_deg, 75);
  }
});

test('side following requires arming and MANUAL and never hides true receiver coverage', () => {
  for (const mutate of [t => { t.armed = false; }, t => { t.flightMode = 'HOLD'; },
    t => { t.uwb.azimuthDeg = 121; }]) {
    const c = new UwbSideFollowController(config); const t = packet(10000); mutate(t);
    const r = c.update({ now: 10000, telemetry: t, connected: true });
    assert.equal(r.throttlePercent, 0); assert.equal(r.steeringDegrees, 0);
    assert.equal(r.pausePropulsion, true);
  }
  const c = new UwbSideFollowController({ ...config, side_receiver_fov_half_deg: 80 });
  assert.equal(c.preflight({ now: 10000, telemetry: packet(10000), connected: true }).safe, false);
});

test('repeated packets cannot bypass velocity acquisition', () => {
  const cold = new UwbSideFollowController(config);
  tick(cold, 10000);const early=packet(10050);
  cold.update({now:10050,telemetry:early,connected:true});
  assert.equal(cold.update({now:10060,telemetry:early,connected:true}).pausePropulsion,true);
});
test('repeated packets cannot reuse a rejected velocity estimate', () => {
  const c = new UwbSideFollowController(config);
  tick(c,10000);tick(c,10100,{targetX:.04});
  const jumped=packet(10200,{targetX:20});
  assert.equal(c.update({now:10200,telemetry:jumped,connected:true}).pausePropulsion,true);
  assert.equal(c.update({now:10210,telemetry:jumped,connected:true}).pausePropulsion,true);
});

test('changed UWB position with the same measurement clock is not a new side reference', () => {
  const c = new UwbSideFollowController(config);
  tick(c,10000);tick(c,10100,{targetX:.04});
  const replay=packet(10100,{targetX:5});
  assert.equal(c.update({now:10110,telemetry:replay,connected:true}).pausePropulsion,true);
});

test('observation clock restart preserves target identity', () => {
  const c = new UwbSideFollowController(config);
  tick(c,10000);tick(c,10100);
  const rollback=packet(10200);rollback.uwb.measurementUpdatedAt=10050;
  c.update({now:10200,telemetry:rollback,connected:true});
  const changed=packet(10300);changed.uwb.sensors[0].tagId=43;
  const result=c.update({now:10300,telemetry:changed,connected:true});
  assert.equal(result.reason,'target_identity_changed');
  assert.equal(result.throttlePercent,0);
});

test('angle tolerance smooths angular correction without suppressing relative-motion control', () => {
  const results=[];
  for(const tolerance of [1,30]){
    const c=new UwbSideFollowController(config);c.setMode('left',2,90,tolerance);
    acquire(c, 2 * Math.cos(85 * RAD), 2 * Math.sin(85 * RAD));
    let result;
    for(let i=0;i<30;i++) result=tick(c,11200+i*100,{x:i*.04,speed:.4,
      targetX:i*.04+2*Math.cos(85*RAD),targetY:2*Math.sin(85*RAD)});
    results.push(result);
  }
  assert.ok(Math.abs(results[1].relativeCorrectionSpeedMps)<Math.abs(results[0].relativeCorrectionSpeedMps)-.01);
  assert.equal(results[0].angleWithinTolerance,false);
  assert.equal(results[1].angleWithinTolerance,true);
});

test('left and right followers acquire from behind and maintain distance and body bearing in a turning-target simulation', () => {
  for (const mode of ['left', 'right']) {
    const c = new UwbSideFollowController(config); c.setMode(mode);
    let x = 0, y = 0, yaw = 0, speed = 0, turn = 0, tx = 4, ty = 0, minimumRange = Infinity;
    const tail = [];
    for (let i = 0; i < 2200; i++) {
      const targetYaw = i < 1000 ? 0 : 20;
      tx += 0.04 * Math.cos(targetYaw * RAD); ty += 0.04 * Math.sin(targetYaw * RAD);
      const r = tick(c, 10000 + i * 100, { x, y, yaw, speed, turn, targetX: tx, targetY: ty });
      assert.ok(Number.isFinite(r.throttlePercent) && Number.isFinite(r.steeringDegrees));
      const steering = clamp(r.steeringDegrees, -0.36 * r.throttlePercent, 0.36 * r.throttlePercent);
      c.trackApplied(r.throttlePercent, steering);
      speed += clamp(r.throttlePercent / 70 * 2 - speed, -0.03, 0.03);
      turn += clamp(steering / 18 * 14 - turn, -2, 2);
      yaw += turn * 0.1; x += speed * Math.cos(yaw * RAD) * 0.1; y += speed * Math.sin(yaw * RAD) * 0.1;
      const range = Math.hypot(tx - x, ty - y); minimumRange = Math.min(minimumRange, range);
      if (i > 2000) tail.push({ range, error: Math.abs(wrap(Math.atan2(ty-y, tx-x)/RAD-yaw-(mode==='left'?90:-90))) });
    }
    const meanRange = tail.reduce((a, b) => a + b.range, 0) / tail.length;
    const meanAngle = tail.reduce((a, b) => a + b.error, 0) / tail.length;
    assert.ok(minimumRange > 0.35, `${mode}: clearance ${minimumRange}`);
    assert.ok(Math.abs(meanRange - 2) < 0.3, `${mode}: range ${meanRange}`);
    assert.ok(meanAngle < 10, `${mode}: angle error ${meanAngle}`);
  }
});
