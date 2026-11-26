import test from 'node:test';
import assert from 'node:assert/strict';
import { UwbSideFollowController } from '../backend/uwb_side_follow.js';

const config={execution_mode:'relative_imu',bearing_sign:1,bearing_scale:1,bearing_offset_deg:0,
 safety_distance_m:.3,following_distance_m:.5,max_speed_mps:2,commissioning_mode:false,
 relative_throttle_limit_percent:70,relative_steering_limit_deg:18,max_yaw_rate_deg_s:14,
 side_receiver_fov_half_deg:120,gps_speed_closed_loop:{enabled:true,acquire_ms:0},
 prediction:{measurement_noise_m:.05},side_follow:{distance_m:2}};
const RAD=Math.PI/180,clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
function sample(at,{x=0,y=0,yaw=0,turn=0,tx=0,ty=2}={}){
 const dx=tx-x,dy=ty-y;
 return {armed:true,flightMode:'MANUAL',pilotSteering:{ready:true,type:0},
  attitude:{yaw,yawRateDegS:turn,updatedAt:at},
  uwb:{online:true,fresh:true,measurementStatus:'trusted',distanceM:Math.hypot(dx,dy),
   azimuthDeg:((Math.atan2(dy,dx)/RAD-yaw+540)%360)-180,measurementUpdatedAt:at,
   sensors:[{receiverId:1,tagId:42,valid:true}],activeReceiverIds:[1]}};
}
function tick(c,at,data){return c.update({now:at,telemetry:sample(at,data),connected:true});}

test('side preflight and shared control work with UWB/IMU and no GPS, position, EKF or velocity',()=>{
 const c=new UwbSideFollowController(config);
 assert.equal(c.preflight({now:10000,telemetry:sample(10000),connected:true}).safe,true);
 tick(c,10000);const r=tick(c,10100);
 assert.equal(r.reason,'side_velocity_confirming');assert.equal(r.gpsSpeedControlActive,false);
 assert.equal(r.absoluteSpeedObservable,false);assert.equal(r.measuredForwardSpeedMps,null);
 assert.equal(r.throttlePercent,0);assert.equal(r.steeringDegrees,0);
 let moving;
 for(let i=2;i<=20;i++)moving=tick(c,10000+i*100,{tx:(i-1)*.04});
 assert.equal(moving.reason,'side_tracking');assert.equal(moving.gpsSpeedControlActive,false);
});

test('adding, losing or corrupting GPS cannot change side control outputs',()=>{
 const bare=new UwbSideFollowController(config),withGps=new UwbSideFollowController(config);
 for(let i=0;i<80;i++){
  const at=10000+i*100,t=sample(at,{tx:3+i*.04,ty:0});
  const r=bare.update({now:at,telemetry:t,connected:true});
  Object.assign(t,{gps:{fixType:i%2?0:3,updatedAt:at},ekf:{healthy:i%2===0,updatedAt:at},
   position:{updatedAt:at},velocity:{vx:i%2?NaN:2,vy:i%2?NaN:-2,updatedAt:at}});
  const g=withGps.update({now:at,telemetry:t,connected:true});
  assert.equal(g.throttlePercent,r.throttlePercent);assert.equal(g.steeringDegrees,r.steeringDegrees);
  assert.equal(g.reason,r.reason);assert.equal(g.gpsSpeedControlActive,false);
 }
});

test('UWB-only side following sustains motion and brakes, remaining neutral if stopping leaves coverage',()=>{
 for(const coverage of [90,120])for(const mode of ['left','right']){
  const c=new UwbSideFollowController({...config,side_receiver_fov_half_deg:coverage});c.setMode(mode);
  let x=0,y=0,yaw=0,speed=0,turn=0,tx=4,ty=0,minRange=Infinity;
  const tracking=[],stopped=[];
  for(let i=0;i<2600;i++){
   if(i<1900){const direction=i<1000?0:20*RAD;tx+=.04*Math.cos(direction);ty+=.04*Math.sin(direction);}
   const r=tick(c,10000+i*100,{x,y,yaw,turn,tx,ty});
   assert.equal(r.gpsSpeedControlActive,false);
   assert.ok(Number.isFinite(r.throttlePercent)&&Number.isFinite(r.steeringDegrees));
   if(r.reason==='side_target_outside_coverage'){
    assert.equal(r.throttlePercent,0);assert.equal(r.steeringDegrees,0);
   }
   const steering=clamp(r.steeringDegrees,-.36*r.throttlePercent,.36*r.throttlePercent);
   c.trackApplied(r.throttlePercent,steering);
   speed+=clamp(r.throttlePercent/70*2-speed,-.03,.03);
   turn+=clamp(steering/18*14-turn,-2,2);
   yaw+=turn*.1;x+=speed*Math.cos(yaw*RAD)*.1;y+=speed*Math.sin(yaw*RAD)*.1;
   const range=Math.hypot(tx-x,ty-y),angle=Math.atan2(ty-y,tx-x)/RAD-yaw;
   const error=Math.abs(((angle-(mode==='left'?90:-90)+540)%360)-180);
   minRange=Math.min(minRange,range);
   if(i>1700&&i<1850)tracking.push({range,error,throttle:r.throttlePercent});
   if(i>2500)stopped.push({range,error,throttle:r.throttlePercent,speed,reason:r.reason});
  }
  const mean=(items,key)=>items.reduce((sum,r)=>sum+r[key],0)/items.length;
  assert.ok(minRange>.35,`${mode}: min range ${minRange}`);
  assert.ok(Math.abs(mean(tracking,'range')-2)<.3,`${mode}: moving range ${mean(tracking,'range')}`);
  assert.ok(mean(tracking,'error')<10,`${mode}: angle error ${mean(tracking,'error')}`);
  assert.ok(mean(tracking,'throttle')>5,'steady relative position must retain learned cruise thrust');
  assert.ok(mean(stopped,'speed')<.05,`${mode}: stopped speed ${mean(stopped,'speed')}`);
  assert.ok(mean(stopped,'throttle')<2,`${mode}: stopped thrust ${mean(stopped,'throttle')}`);
  assert.ok(stopped.every(r=>r.reason==='side_tracking'||coverage===90&&r.reason==='side_target_outside_coverage'),
   `${mode}: stopping must either retain coverage or explicitly neutralize on coverage loss`);
 }
});

test('fresh sparse UWB samples acquire relative motion without waiting forever',()=>{
 const c=new UwbSideFollowController({...config,uwb_timeout_ms:450});
 tick(c,10000,{tx:3,ty:0});
 for(let i=1;i<6;i++){
  const r=tick(c,10000+i*350,{tx:3+i*.14,ty:0});
  assert.equal(r.reason,i<4?'side_velocity_confirming':'side_tracking');
 }
});

test('a forward-only follower explicitly waits when a stationary target is aft of a non-90-degree reference',()=>{
 const c=new UwbSideFollowController(config);c.setMode('left',2,60,10);
 tick(c,10000,{tx:2*Math.cos(85*RAD),ty:2*Math.sin(85*RAD)});
 const r=tick(c,10100,{tx:2*Math.cos(85*RAD),ty:2*Math.sin(85*RAD)});
 assert.equal(r.reason,'side_target_behind_reference');assert.equal(r.pausePropulsion,true);
 assert.equal(r.throttlePercent,0);assert.equal(r.steeringDegrees,0);
});

test('measured bearing and its published angle error use the same timestamp during yaw',()=>{
 const c=new UwbSideFollowController(config);
 tick(c,10000,{tx:.2,ty:2});tick(c,10100,{tx:.2,ty:2});
 const t=sample(10100,{tx:.2,ty:2});t.attitude={yaw:20,yawRateDegS:0,updatedAt:10200};
 const r=c.update({now:10200,telemetry:t,connected:true});
 assert.equal(r.bearingErrorDeg,((r.bearingDeg-r.desiredBearingDeg+540)%360)-180);
 assert.equal(r.angleWithinTolerance,Math.abs(r.bearingErrorDeg)<=r.sideAngleToleranceDeg);
});

test('reported receiver coverage can only narrow the configured side limit',()=>{
 const c=new UwbSideFollowController({...config,side_receiver_fov_half_deg:90}),t=sample(10000);
 t.uwb.sensors[0].fovHalfDeg=89;
 assert.equal(c.preflight({now:10000,telemetry:t,connected:true}).reason,'side_receiver_coverage_required');
 c.setMode('left',2,75,10);
 assert.equal(c.preflight({now:10000,telemetry:t,connected:true}).safe,true);
 const r=c.update({now:10000,telemetry:t,connected:true});
 assert.equal(r.reason,'side_target_outside_coverage');assert.equal(r.throttlePercent,0);
});

test('negative UWB surge error unwinds learned thrust instead of building a deceleration rebound',()=>{
 const c=new UwbSideFollowController(config);
 for(let i=0;i<40;i++)tick(c,10000+i*100,{tx:i*.04,ty:2});
 let previous=c.relativeImuControl.cruise;
 for(let i=1;i<10;i++){
  const r=tick(c,13900+i*100,{x:i*.03,tx:1.56,ty:2});
  if(r.relativeSurgeErrorMps<0)assert.ok(c.relativeImuControl.cruise<=previous+1e-8);
  previous=c.relativeImuControl.cruise;
 }
});

test('complete raw USB near-distance observations stop before the admitted range catches up',()=>{
 for(const rawAt of [10100,1]){
  const c=new UwbSideFollowController(config);tick(c,10000,{tx:3,ty:0});
  const t=sample(10100,{tx:3,ty:0});t.uwb.source='USB_SERIAL';
  Object.assign(t.uwb.sensors[0],{rawDistanceM:.29,receivedMeasurementAt:rawAt,
   rawObservation:{at:rawAt,distanceM:.29,azimuthDeg:0,tagId:42}});
  const r=c.update({now:10100,telemetry:t,connected:true});
  if(rawAt===10100){assert.equal(r.reason,'holding_distance');assert.equal(r.throttlePercent,0);assert.equal(r.steeringDegrees,0);}
  else assert.notEqual(r.reason,'holding_distance','an old raw guard cannot be treated as a fresh near target');
 }
});

test('a fresh raw USB bearing beyond coverage neutralizes even if smoothing keeps its admitted bearing inside',()=>{
 const c=new UwbSideFollowController({...config,side_receiver_fov_half_deg:90});
 tick(c,10000,{tx:3*Math.cos(89*RAD),ty:3*Math.sin(89*RAD)});
 const t=sample(10100,{tx:3*Math.cos(89*RAD),ty:3*Math.sin(89*RAD)});t.uwb.source='USB_SERIAL';
 Object.assign(t.uwb.sensors[0],{rawObservation:{at:10100,distanceM:3,azimuthDeg:90.1,tagId:42}});
 const r=c.update({now:10100,telemetry:t,connected:true});
 assert.equal(r.reason,'side_target_outside_coverage');assert.equal(r.throttlePercent,0);assert.equal(r.steeringDegrees,0);
});

test('a newer partial near range cannot be hidden by a still-fresh complete far observation',()=>{
 const c=new UwbSideFollowController(config);tick(c,10000,{tx:3,ty:0});
 const t=sample(10100,{tx:3,ty:0});
 Object.assign(t.uwb.sensors[0],{rawObservation:{at:10000,tagId:42,distanceM:3,azimuthDeg:0},
  rawDistanceM:.25,rawDistanceUpdatedAt:10100});
 const r=c.update({now:10100,telemetry:t,connected:true});
 assert.equal(r.reason,'holding_distance');assert.equal(r.throttlePercent,0);assert.equal(r.steeringDegrees,0);
});
