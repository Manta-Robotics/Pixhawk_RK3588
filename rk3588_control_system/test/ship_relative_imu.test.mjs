import {LastUwbPointApproach} from '../backend/uwb_loss_policy.js';
import {UwbGpsDriftHold} from '../backend/uwb_gps_drift_hold.js';
import test from 'node:test';
import {UwbAutoResume} from '../backend/uwb_auto_resume.js';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import vm from 'node:vm';
import {fileURLToPath} from 'node:url';
import {NeuralUwbFollowController} from '../backend/neural_uwb_follow.js';
import {UwbFollowController} from '../backend/uwb_follow.js';
import {IntermittentUwbFollow} from '../backend/uwb_target_prediction.js';
const config={execution_mode:'relative_imu',bearing_sign:1,bearing_scale:1,bearing_offset_deg:0,
 following_distance_m:.5,safety_distance_m:.3,safety_resume_distance_m:1.2,hard_stop_enabled:false,
 max_speed_mps:2,commissioning_speed_mps:2,relative_throttle_limit_percent:70,
 relative_steering_limit_deg:18,max_yaw_rate_deg_s:14,controller_profile:'traditional_fast',
 prediction:{enabled:true}};
function packet(t,d=2,yaw=0,bearing=0){return {armed:true,flightMode:'MANUAL',gps:{fixType:0},
 position:{updatedAt:0},velocity:{vx:null,vy:null},ekf:{healthy:false},pilotSteering:{ready:true,type:0},
 attitude:{yaw,yawRateDegS:0,updatedAt:t},
 uwb:{online:true,fresh:true,distanceM:d,azimuthDeg:bearing,measurementUpdatedAt:t,measurementStatus:'trusted'}};}

test('PPO missing-input experiment has no GPS dependence and labels absolute velocity imputation',()=>{
 const neuralConfig={...config,neural_model_path:fileURLToPath(new URL('../models/smart_usv_uwb_policy.json',import.meta.url))};
 const controllers=[new NeuralUwbFollowController(neuralConfig),new NeuralUwbFollowController(neuralConfig)];
 for(let t=1000;t<=2000;t+=100){const a=packet(t,2),b=structuredClone(a);
  b.velocity={vx:100,vy:-100};b.gps={fixType:6};b.position={updatedAt:t};b.ekf={healthy:true,updatedAt:t};
  const result=[a,b].map((telemetry,i)=>controllers[i].update({now:t,telemetry,connected:true}));
  assert.deepEqual(result[0],result[1]);assert.equal(result[0].neuralAbsoluteVelocityMissing,true);
  assert.equal(result[0].neuralObservation[10],0);assert.equal(result[0].neuralObservation[11],0);
  assert.equal(result[0].absoluteSpeedObservable,false);
 }
 controllers[0].actor.infer=()=>[1,1];
 const stopped=controllers[0].update({now:2100,telemetry:packet(2100,.29),connected:true});
 assert.equal(stopped.throttlePercent,0);assert.equal(stopped.steeringDegrees,0);
});

test('GPS-free controller accepts only UWB/IMU and never presents throttle as absolute velocity',()=>{
 const c=new UwbFollowController(config),m=packet(1000);
 const r=c.update({now:1000,telemetry:m,connected:true});
 assert.equal(r.safe,true);assert.equal(r.controlMode,'relative_manual');
 assert.equal(r.absoluteSpeedObservable,false);assert.equal(r.forwardSpeedMps,null);
 assert.equal(r.navigationAvailable,false);assert.ok(r.throttlePercent>0);
 m.attitude.updatedAt=0;assert.equal(c.preflight({now:1000,telemetry:m,connected:true}).reason,'imu_stale');
});

test('GPS position and ground velocity cannot influence relative estimation or control',()=>{
 const controllers=[new UwbFollowController(config),new UwbFollowController(config)];
 const wrappers=[new IntermittentUwbFollow(config.prediction,config),new IntermittentUwbFollow(config.prediction,config)];
 for(let t=1000;t<=4000;t+=100){
  const a=packet(t,2+.0001*(t-1000)),b=structuredClone(a);
  Object.assign(b,{gps:{fixType:6},velocity:{vx:900,vy:-800},position:{lat:10,lon:20,updatedAt:t},ekf:{healthy:true,updatedAt:t}});
  const results=[a,b].map((telemetry,i)=>wrappers[i].update({controller:controllers[i],now:t,telemetry,connected:true}));
  assert.deepEqual(results[0],results[1]);
  assert.equal(results[0].targetEstimate.referenceFrame,'yaw_stabilized_relative');
  assert.equal(results[0].targetEstimate.targetVelocityNedMps,null);
 }
});

test('IMU rotation compensation does not invent translation while own boat turns',()=>{
 const c=new UwbFollowController(config),p=new IntermittentUwbFollow(config.prediction,config);let r;
 for(let t=1000;t<=4000;t+=100){const yaw=(t-1000)*.005;
  r=p.update({controller:c,now:t,telemetry:packet(t,3,yaw,-yaw),connected:true});}
 assert.equal(r.targetEstimate.velocityEstimate.trusted,true);
 const v=r.targetEstimate.relativeVelocityHeadingMps;
 assert.ok(Math.hypot(v.x,v.y)<1e-8);
});

test('relative velocity loop learns matching thrust with no GPS or speed feedback',()=>{
 const c=new UwbFollowController(config);let d=4,v=0,min=d;const tail=[];
 for(let i=0;i<800;i++){
  const t=1000+100*i,r=c.update({now:t,telemetry:packet(t,d),connected:true});
  v+=Math.max(-.025,Math.min(.025,r.throttlePercent/70*2-v));d+=(.8-v)*.1;min=Math.min(min,d);
  if(i>600)tail.push(d);
 }
 assert.ok(min>.3,`minimum distance ${min}`);assert.ok(d<1,`final distance ${d}`);
 assert.ok(Math.max(...tail)-Math.min(...tail)<.1,`tail range ${Math.min(...tail)}..${Math.max(...tail)}; final ${d}; speed ${v}`);
});

test('unchanged 0.3 m safety guard neutralizes actual throttle without waiting for slew',()=>{
 const c=new UwbFollowController(config);
 for(let t=1000;t<=3000;t+=100)c.update({now:t,telemetry:packet(t,4),connected:true});
 const r=c.update({now:3100,telemetry:packet(3100,.29),connected:true});
 assert.equal(r.throttlePercent,0);assert.equal(r.steeringDegrees,0);
});

test('real wrapper and repeated UWB frames retain stable relative feedback without a long-window velocity lag',()=>{
 const c=new UwbFollowController(config),p=new IntermittentUwbFollow(config.prediction,config);
 let d=4,v=0,measured=4;let at=1000;const tail=[];
 for(let i=0;i<1000;i++){
  const t=1000+i*100;if(i%2===0){measured=d;at=t;}
  const m=packet(t,measured);m.uwb.measurementUpdatedAt=at;
  const r=p.update({controller:c,now:t,telemetry:m,connected:true});assert.equal(r.safe,true);
  v+=Math.max(-.025,Math.min(.025,r.throttlePercent/70*2-v));d+=(.8-v)*.1;
  assert.ok(d>.3);if(i>800)tail.push(d);
 }
 assert.ok(Math.max(...tail)-Math.min(...tail)<.1);assert.ok(d<1);
});

test('GPS-free wait remains neutral and exits at the original 5 second deadline',()=>{
 const c=new UwbFollowController(config),p=new IntermittentUwbFollow(config.prediction,config);
 for(let t=1000;t<=3000;t+=100)p.update({controller:c,now:t,telemetry:packet(t,1),connected:true});
 let r;
 for(let t=3100;t<=8000;t+=100){const m=packet(t,1);m.uwb.online=false;m.uwb.fresh=false;
  r=p.update({controller:c,now:t,telemetry:m,connected:true});
  assert.equal(r.safe,true);assert.equal(r.throttlePercent,0);assert.equal(r.steeringDegrees,0);
 }
 const m=packet(8100);m.uwb.online=false;m.uwb.fresh=false;
 r=p.update({controller:c,now:8100,telemetry:m,connected:true});
 assert.equal(r.safe,false);assert.equal(r.reason,'prediction_wait_timeout');
});

test('production server resumes GPS-free throttle control without velocity-unit assumptions',()=>{
 const source=fs.readFileSync(new URL('../backend/server.js',import.meta.url),'utf8');
 const loop=source.slice(source.indexOf('function updateUwbFollow('),source.indexOf('function updateTelemetry('));
 const c=new UwbFollowController(config),p=new IntermittentUwbFollow(config.prediction,config),logs=[];
 const box={now:1000,Date:{now:()=>box.now},uwbGpsDriftHold:new UwbGpsDriftHold(),uwbAutoResume:new UwbAutoResume(),uwbFollowState:{active:true,status:'tracking',reason:'starting'},
  uwbFollowController:c,intermittentUwbFollow:p,uwbFollowControlMode:'auto',uwbFollowTransitionBusy:false,
  systemState:{isConnected:true,telemetry:packet(1000)},uwbHoldingEnteredAt:0,uwbResumeStartedAt:0,
  sharedUwbControlTelemetry:()=>box.systemState.telemetry,
  publishUwbFollowState:(r,active)=>{box.uwbFollowState={...r,active};},recordUwbTestSample:()=>{},
  sendUwbRelativeDrive:r=>({safe:true,throttle:r.throttlePercent,steering:r.steeringDegrees}),
  sendUwbFollowStop:()=>{},maintainUwbHoldingMode:()=>true,resetUwbHoldTransition:()=>{},addLog:(_tag,s)=>logs.push(s),
  disarmAndReturnManual:()=>{throw Error('Unexpected disarm');}};
 const context=vm.createContext(Object.assign(box, {lastUwbPointApproach:new LastUwbPointApproach(),UWB_HOLD_ON_POSITION_LOSS:false}));vm.runInContext(loop,context);
 for(let t=1000;t<=5000;t+=100){box.now=t;box.systemState.telemetry=packet(t,2);
  if(t>=3100&&t<=3300){box.systemState.telemetry.uwb.online=false;box.systemState.telemetry.uwb.fresh=false;}
  vm.runInContext('updateUwbFollow()',context);assert.equal(box.uwbFollowState.active,true);
 }
 assert.equal(box.uwbFollowState.status,'tracking');assert.ok(logs.some(s=>s.includes('Relative UWB/IMU tracking; throttle')));
 assert.ok(logs.every(s=>!s.includes('m/s')));
});

const coastConfig = {
 ...config, uwb_timeout_ms: 450, relative_throttle_decel_percent_s: 45,
 rear_coast_guard: { enabled: true },
};
function withGroundSpeed(telemetry, now, speed) {
 return Object.assign(telemetry, {
  gps: { fixType: 3, updatedAt: now },
  ekf: { healthy: true, updatedAt: now },
  position: { updatedAt: now },
  velocity: { vx: speed, vy: 0 },
 });
}

test('rear follow reserves stopping distance while the UWB range rate is zero', () => {
 const controller = new UwbFollowController(coastConfig);
 const telemetry = withGroundSpeed(packet(1000, 2), 1000, .4);
 const result = controller.update({ now: 1000, telemetry, connected: true });
 assert.equal(result.rangeRateMps, 0);
 assert.ok(Math.abs(result.rearCoast.followingDistanceM - 1.15) < 1e-9);
 assert.ok(Math.abs(result.rearCoast.coastDistanceM - .51) < 1e-9);
 assert.equal(result.gpsSpeedControlActive, false);
 assert.ok(result.throttlePercent > 0);

 const hazard = withGroundSpeed(packet(1100, .95), 1100, .4);
 const stopped = controller.update({ now: 1100, telemetry: hazard, connected: true });
 assert.equal(stopped.reason, 'holding_distance');
 assert.equal(stopped.throttlePercent, 0);
 assert.equal(stopped.steeringDegrees, 0);
});

test('rear coast braking reserves coasting distance for stale ground speed and smooths regular braking', () => {
 const controller = new UwbFollowController(coastConfig);
 let result;
 for (let now = 1000; now <= 1700; now += 100) {
  result = controller.update({ now, telemetry: withGroundSpeed(packet(now, 3), now, .4), connected: true });
 }
 const braking = controller.update({ now: 1800,
  telemetry: withGroundSpeed(packet(1800, 1.13), 1800, .4), connected: true });
 assert.ok(braking.throttlePercent < result.throttlePercent);
 assert.ok(result.throttlePercent - braking.throttlePercent <= 4.5 + 1e-9);
 const stale = withGroundSpeed(packet(1900, 2), 1000, 0);
 const held = controller.update({ now: 1900, telemetry: stale, connected: true });
 assert.equal(held.rearCoast.speedSource, 'configured_limit');
 assert.equal(held.rearCoast.speedMps, 2);
 assert.equal(held.throttlePercent, 0);
});

test('calibrated low-speed profile holds neutral before using a shorter distance without GPS', () => {
 const controller = new UwbFollowController({
  ...coastConfig, rear_coast_guard: { enabled: true, uwb_only_low_speed: {
   enabled: true, speed_bound_mps: .72, throttle_limit_percent: 18, neutral_settle_ms: 8000,
  } },
 });
 let result;
 for (let now = 1000; now <= 8900; now += 100) {
  result = controller.update({ now, telemetry: packet(now, 2.1), connected: true });
  assert.equal(result.throttlePercent, 0);
  assert.equal(result.rearCoast.speedSource, 'configured_limit');
 }
 for (let now = 9000; now <= 10500; now += 100) {
  result = controller.update({ now, telemetry: packet(now, 4), connected: true });
  assert.equal(result.rearCoast.speedSource, 'low_speed_profile');
  assert.ok(result.throttlePercent <= 18);
  assert.ok(result.rearCoast.followingDistanceM >= 1.5 && result.rearCoast.followingDistanceM <= 2);
 }
 assert.ok(result.throttlePercent > 0);
 controller.reset({ preserveRearCoast: true });
 result = controller.update({ now: 10900, telemetry: packet(10900, 2.4), connected: true });
 assert.equal(result.rearCoast.speedSource, 'low_speed_profile');
 assert.ok(result.throttlePercent > 0);
 const faster = withGroundSpeed(packet(11000, 4), 11000, .9);
 controller.update({ now: 11000, telemetry: faster, connected: true });
 result = controller.update({ now: 11100, telemetry: packet(11100, 4), connected: true });
 assert.equal(result.rearCoast.speedSource, 'configured_limit');
 assert.equal(result.throttlePercent, 0);
 controller.reset();
 result = controller.update({ now: 11500, telemetry: packet(11500, 4), connected: true });
 assert.equal(result.rearCoast.speedSource, 'configured_limit');
 assert.equal(result.throttlePercent, 0);
});

test('closer rear follow keeps its steady reference and raises protection as a UWB fix ages', () => {
 const controller = new UwbFollowController({
  ...coastConfig, rear_coast_guard: { enabled: true, uwb_only_low_speed: {
   enabled: true, speed_bound_mps: .90, throttle_limit_percent: 24, neutral_settle_ms: 8000,
   target_distance_m: 1.84,
  } },
 });
 let result;
 for (let now = 1000; now <= 11500; now += 100) {
  result = controller.update({ now, telemetry: packet(now, 3), connected: true });
 }
 assert.equal(result.rearCoast.speedSource, 'low_speed_profile');
 assert.equal(result.rearCoast.followingDistanceM, 1.84);
 assert.ok(result.rearCoast.stopDistanceM < 1.84);
 assert.ok(result.throttlePercent > 18 && result.throttlePercent <= 24);

 const aging = packet(11600, 1.90);
 aging.uwb.measurementUpdatedAt = 11250;
 const protectedResult = controller.update({ now: 11600, telemetry: aging, connected: true });
 assert.equal(protectedResult.reason, 'holding_distance');
 assert.ok(protectedResult.rearCoast.stopDistanceM > 1.90);
 assert.equal(protectedResult.throttlePercent, 0);
 assert.equal(protectedResult.steeringDegrees, 0);
});
