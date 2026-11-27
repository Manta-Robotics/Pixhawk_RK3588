// Relative following uses UWB polar observations and IMU attitude. Optional
// GPS speed feedback supplements surge control; learned cruise thrust alone
// is NOT an absolute speed measurement.
import { UwbGpsSpeedLoop } from './uwb_gps_speed.js';
import { UwbRelativeNmpc } from './uwb_relative_nmpc.js';
import { rearCoastConstraint } from './uwb_rear_coast.js';
import {usableUwbPath} from './uwb_path_integration.js';
const clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
const wrap=x=>((x+180)%360+360)%360-180;
// Add a body-bearing constraint to the original relative-motion follower.
// All velocities here are UWB-relative; learned thrust is only a nominal
// lookahead for steering, never a measurement of either vessel's speed.
function bodyBearingConstraint(reference,c,d,cruise,deceleration){
 const angle=reference.bearingDeg*Math.PI/180,p=reference.relativeBodyM;
 const positionError={x:p.x-reference.distanceM*Math.cos(angle),y:p.y-reference.distanceM*Math.sin(angle)};
 const radius=Math.max(.01,Math.hypot(p.x,p.y)),unit={x:p.x/radius,y:p.y/radius};
 const bearingError=wrap(Math.atan2(p.y,p.x)*180/Math.PI-reference.bearingDeg);
 // Keep a quiet inner band instead of continuously chasing the exact FOV
 // edge at +/-90. Outside it, blend to full correction at the allowed limit.
 const quietAngle=reference.angleToleranceDeg*.5;
 const angularScale=clamp((Math.abs(bearingError)-quietAngle)/quietAngle,0,1);
 const correction={x:(radius-reference.distanceM)*unit.x+reference.distanceM*(unit.x-Math.cos(angle))*angularScale,
  y:(radius-reference.distanceM)*unit.y+reference.distanceM*(unit.y-Math.sin(angle))*angularScale};
 const v=reference.relativeVelocityBodyMps,gain=reference.positionGain;
 const speedLimit=Math.min(reference.maxSpeedMps,c.maxSpeedMps,c.commissioningMode?c.commissioningSpeedMps:c.maxSpeedMps);
 const nominalScale=c.relativeThrottleLimitPercent/c.maxSpeedMps;
 const lookahead=Math.max(.2,cruise/nominalScale+Math.max(0,v.x)+gain*Math.abs(correction.x));
 const heading=Math.atan2(v.y+gain*correction.y,lookahead);
 const rangeLimit=Math.sqrt(2*deceleration*Math.max(0,d-c.safetyDistanceM-reference.uncertaintyM));
 const closing=clamp(gain*(correction.x+Math.abs(correction.y*Math.sin(heading))),-c.maxReverseSpeedMps,Math.min(speedLimit,rangeLimit));
 return {desiredBearingDeg:reference.bearingDeg,bearingErrorDeg:bearingError,
  angleWithinTolerance:Math.abs(bearingError)<=reference.angleToleranceDeg,
  positionErrorBodyM:positionError,positionErrorM:Math.hypot(positionError.x,positionError.y),
  headingErrorDeg:heading*180/Math.PI,speedLimitMps:speedLimit,
  relativeCorrectionSpeedMps:closing,relativeSurgeErrorMps:clamp(closing+v.x,-c.maxReverseSpeedMps,speedLimit),
  bearingRateFeedForwardDegS:(p.x*v.y-p.y*v.x)/(radius*radius)*180/Math.PI,
  relativeVelocityBodyMps:{...v},throttleLimitPercent:Math.min(c.relativeThrottleLimitPercent,speedLimit*nominalScale)};
}
export class RelativeImuControl {
 constructor(config,rearCoastMotion={established:false,neutralSince:null}){
  this.c=config;this.rearCoastMotion=rearCoastMotion;this.reset();
 }
 reset(){this.at=null;this.measurementAt=null;this.distance=null;this.rangeRate=0;this.cruise=0;this.throttle=0;this.steering=0;this.bearing=null;this.gpsSpeed=new UwbGpsSpeedLoop(this.c);this.nmpc=new UwbRelativeNmpc(this.c);}
 pause(){
  if(this.c.relativeNmpc?.enabled){
   // Neutral actuators do not imply the hull stopped instantly. Retain the
   // bounded motion history/model through a short interruption.
   this.throttle=0;this.steering=0;this.nmpc.trackApplied(0,0);this.gpsSpeed.reset();return;
  }
  const cruise=this.cruise;this.reset();this.cruise=cruise;
 }
 trackApplied(throttle,steering){
  if(!this.c.relativeNmpc?.enabled)return;
  this.throttle=throttle;this.steering=steering;this.nmpc.trackApplied(throttle,steering);
 }
 updatePredictive({now,dt,d,preflight,telemetry,estimate,referenceThrottle,desiredClosing}){
  const c=this.c,safety=d<=c.safetyDistanceM;
  // The admitted posterior is already filtered. A second body-angle low-pass
  // lags vessel yaw and invents target lateral motion during an actual turn.
  const measuredBearing=wrap(preflight.azimuthDeg*c.bearingSign*c.bearingScale+c.bearingOffsetDeg);
  // Reuse the existing quality/acquisition gate. The enabled NMPC branch
  // replaces the PI actuator request with GPS-state-feedback optimization.
  const gps=this.gpsSpeed.update({now,telemetry,bearingDeg:this.bearing,rangeRateMps:this.rangeRate,
   desiredClosingMps:desiredClosing,appliedThrottle:this.throttle,stop:safety});
  const plan=safety?{feasible:false,reason:'holding_distance',mode:gps.active?'gps_imu':'uwb_imu_relative',path:[]}
   :this.nmpc.solve({now,telemetry,range:d,bearing:measuredBearing,estimate,referenceThrottle,gpsAvailable:gps.active});
  this.throttle=plan.feasible?plan.throttlePercent:0;
  this.steering=plan.feasible?plan.steeringDegrees:0;
  this.nmpc.trackApplied(this.throttle,this.steering);this.gpsSpeed.trackApplied(this.throttle,dt);
  this.cruise=clamp(this.cruise+(this.throttle-referenceThrottle)*dt,0,c.relativeThrottleLimitPercent);
  return {safe:true,reason:safety?'holding_distance':plan.feasible?'tracking':`nmpc_${plan.reason}`,
   status:safety?'holding':plan.feasible?'tracking':'waiting_target',pausePropulsion:!safety&&!plan.feasible,
   controlMode:'relative_manual',requiredFlightMode:'MANUAL',commandFrame:'BODY_RELATIVE',relativeImuControl:true,
   planner:'nmpc',nmpcActive:plan.feasible,nmpcMode:plan.mode,nmpc:plan,
   navigationAvailable:gps.active,navigationReason:gps.active?null:'uwb_imu_only',
   gpsSpeedControlActive:gps.active,gpsSpeedControlReason:gps.active?'gps_nmpc_state_feedback':gps.reason,
   speedControlMode:gps.active?'gps_nmpc_closed_loop':'uwb_relative_nmpc',
   measuredForwardSpeedMps:gps.active?gps.measuredForwardSpeedMps:null,
   absoluteSpeedObservable:gps.active,forwardSpeedMps:gps.active&&plan.feasible?plan.nominalSpeedMps:null,
   desiredSpeedMps:gps.active&&plan.feasible?plan.nominalSpeedMps:null,velocityNed:null,
   distanceM:d,bearingDeg:preflight.azimuthDeg*c.bearingSign*c.bearingScale+c.bearingOffsetDeg,
   controlBearingDeg:this.bearing,rangeRateMps:this.rangeRate,rangeErrorM:d-c.followingDistanceM,
   desiredClosingSpeedMps:desiredClosing,throttlePercent:this.throttle,steeringDegrees:this.steering,
   desiredThrottlePercent:this.throttle,yawRateDegS:plan.feasible?plan.yawRateDegS:0,
   yawRateRadS:plan.feasible?plan.yawRateDegS*Math.PI/180:0,
   holdingDistanceM:c.safetyDistanceM,hardStopResumeDistanceM:c.hardStopResumeDistanceM,
   speedFeedForwardSource:gps.active?'gps_state_feedback_nmpc':'relative_state_nmpc',
   relativeBodyM:{x:d*Math.cos(this.bearing*Math.PI/180),y:d*Math.sin(this.bearing*Math.PI/180)}};
 }
 update({now,preflight,telemetry,estimate,guidance,policy=null,reference=null}){
  const c=this.c,d=preflight.distanceM;
  const dt=this.at===null?.1:clamp((now-this.at)/1000,.001,.25);
  const bearing=wrap(preflight.azimuthDeg*c.bearingSign*c.bearingScale+c.bearingOffsetDeg);
  const rawControl=telemetry.uwb?.controlSource==='raw'||telemetry.uwb?.directControl===true;
  this.bearing=rawControl||this.bearing===null?bearing:wrap(this.bearing+c.bearingFilterAlpha*wrap(bearing-this.bearing));
  const sampleAt=telemetry.uwb.measurementUpdatedAt;
  const observed=!estimate || ['measured','recovering'].includes(estimate.source);
  if(observed && Number.isFinite(sampleAt) && (this.measurementAt===null || sampleAt>this.measurementAt)){
   if(this.distance!==null && this.measurementAt!==null && sampleAt-this.measurementAt<=c.uwbTimeoutMs){
    const sampleDt=(sampleAt-this.measurementAt)/1000;
    const measured=clamp((d-this.distance)/sampleDt,-3,3);
    const alpha=1-Math.pow(1-c.targetSpeedAlpha,sampleDt/.1);
    this.rangeRate+=alpha*(measured-this.rangeRate);
   }
   this.distance=d;this.measurementAt=sampleAt;
  }
  // Relative velocity responds to OUR acceleration too. A long target-motion
  // window is useful for prediction but introduces destabilizing feedback lag.
  this.at=now;
  const rearCoast = !reference && !policy && c.rearCoastGuard?.enabled
   ? rearCoastConstraint({ now, telemetry, config: c, appliedThrottle: this.throttle, motion: this.rearCoastMotion }) : null;
  const followingDistance=reference?.distanceM??rearCoast?.followingDistanceM??c.followingDistanceM;
  const error=d-followingDistance;
  const distanceDeadband=rearCoast?.closeRangeTracking?Math.min(c.rangeDeadbandM,.04):c.rangeDeadbandM;
  const controlled=Math.abs(error)<=distanceDeadband?0:error;
  const progress=clamp((d-c.distanceHoldUpperM)/Math.max(.01,c.safetyResumeDistanceM-c.distanceHoldUpperM),0,1);
  const approachLimit=c.closeApproachMaxSpeedMps*progress+c.rangeGain*Math.max(0,d-c.safetyResumeDistanceM);
  const deceleration=Math.max(.05,c.prediction.braking_deceleration_mps2??.3);
  const age=Math.max(0,(now-telemetry.uwb.measurementUpdatedAt)/1000);
  const reaction=.6+Math.min(age,c.uwbTimeoutMs/1000);
  const margin=Math.max(.05,c.prediction.measurement_noise_m??.12);
  const clearance=Math.max(0,d-(rearCoast?.stopDistanceM??followingDistance+margin));
  const brakingLimit=Math.max(0,Math.sqrt((deceleration*reaction)**2+2*deceleration*clearance)-deceleration*reaction);
  const desiredClosing=clamp(c.rangeGain*controlled,-c.maxReverseSpeedMps,Math.min(approachLimit,.5*brakingLimit,c.maxSpeedMps));
  const bearingReference=reference?bodyBearingConstraint(reference,c,d,this.cruise,deceleration):null;
  const rateError=bearingReference?bearingReference.relativeSurgeErrorMps:desiredClosing+this.rangeRate;
  // PI on relative velocity learns thrust needed to match the other boat,
  // including a steady current load, without inventing either boat's speed.
  const nominalScale=c.relativeThrottleLimitPercent/c.maxSpeedMps;
  const kp=2*nominalScale,ki=.4*nominalScale;
  const previousCruise=this.cruise;
  this.cruise=clamp(this.cruise+ki*rateError*dt,0,c.relativeThrottleLimitPercent);
  let requested=this.cruise+kp*rateError;
  if((requested>c.relativeThrottleLimitPercent && rateError>0)||(requested<0 && rateError<0))this.cruise=previousCruise;
  requested=clamp(this.cruise+kp*rateError,0,c.relativeThrottleLimitPercent);
  if(policy)requested=clamp(policy.nominalThrottlePercent,0,c.relativeThrottleLimitPercent);
  const path=telemetry.uwbPath;
  const pathReady=!reference&&!policy&&c.pathFollow?.enabled===true&&c.gpsSpeedClosedLoop?.enabled===true&&usableUwbPath(path,telemetry,now,c);
  if(!reference&&!rearCoast&&c.relativeNmpc?.enabled&&!rawControl&&!pathReady)return this.updatePredictive({now,dt,d,preflight,telemetry,estimate,
   referenceThrottle:requested,desiredClosing});
  const gps=reference?{active:false,reason:'side_uwb_only'}:this.gpsSpeed.update({now,telemetry,bearingDeg:this.bearing,rangeRateMps:this.rangeRate,
   desiredClosingMps:desiredClosing,appliedThrottle:this.throttle,policySpeedMps:policy?.nominalSpeedMps??(pathReady?path.desiredSpeedMps:undefined),
   stop:d<=c.safetyDistanceM});
  if(gps.active)requested=gps.throttlePercent;
  const closing=Math.max(0,-this.rangeRate);
  const braking=closing>brakingLimit+.02;
  const coastBraking = rearCoast && d < followingDistance && rearCoast.speedSource === 'ground_velocity';
  if(braking||coastBraking)requested=Math.min(requested,Math.max(0,this.throttle-c.throttleDecelPercentS*dt
   -(braking&&!rearCoast?kp*(closing-brakingLimit):0)));
  const pathActive=pathReady&&gps.active;
  const turn=bearingReference?guidance.command({headingErrorDeg:bearingReference.headingErrorDeg,
   measuredYawRateDegS:preflight.measuredYawRateDegS,maximumYawRateDegS:c.maxYawRateDegS})
   :pathActive?{speedScale:Math.max(0,Math.cos(path.headingErrorDeg*Math.PI/180)),desiredYawRateDegS:clamp(path.yawRateDegS,-c.maxYawRateDegS,c.maxYawRateDegS)}:policy?{speedScale:Math.max(0,Math.cos(policy.headingErrorDeg*Math.PI/180)),
   desiredYawRateDegS:clamp(policy.yawRateDegS,-c.maxYawRateDegS,c.maxYawRateDegS)}
   :guidance.command({headingErrorDeg:this.bearing,measuredYawRateDegS:preflight.measuredYawRateDegS,
    forwardSpeedMps:0,maximumYawRateDegS:c.maxYawRateDegS});
  if(bearingReference)turn.desiredYawRateDegS=clamp(turn.desiredYawRateDegS
   +(1+guidance.yawRateDamping)*bearingReference.bearingRateFeedForwardDegS,-c.maxYawRateDegS,c.maxYawRateDegS);
  const alignment=reference?1:clamp((c.bearingStopDeg-Math.abs(this.bearing))/(c.bearingStopDeg-c.bearingSlowdownDeg),0,1);
  requested*=turn.speedScale*alignment;
  if(rearCoast?.throttleLimit!==undefined)requested=Math.min(requested,rearCoast.throttleLimit);
  const holdingDistance = Math.max(c.safetyDistanceM, rearCoast?.stopDistanceM ?? 0);
  const observedDistance = telemetry.uwb.distanceM;
  const safety=rearCoast?.stabilizing || d<=holdingDistance
   || (rearCoast && Number.isFinite(observedDistance) && observedDistance<=holdingDistance);
  const pathHolding=pathActive&&path.desiredSpeedMps<=1e-6;
  if(bearingReference)requested=Math.min(requested,bearingReference.throttleLimitPercent);
  const referenceHolding=bearingReference&&bearingReference.positionErrorM<.01
   &&Math.hypot(reference.relativeVelocityBodyMps.x,reference.relativeVelocityBodyMps.y)<.01&&this.cruise<.01;
  if(safety||pathHolding||referenceHolding){requested=0;this.cruise=rearCoast&&safety?0:Math.min(this.cruise,this.throttle);}
  const step=(requested<this.throttle?c.throttleDecelPercentS:c.throttleAccelPercentS)*dt;
  this.throttle+=clamp(requested-this.throttle,-step,step);
  if(safety || pathHolding || referenceHolding || braking&&!rearCoast || alignment===0)this.throttle=Math.min(this.throttle,requested);
  if(bearingReference)this.throttle=Math.min(this.throttle,bearingReference.throttleLimitPercent);
  // Track the applied actuator, including slew/braking/turn saturation. A
  // cruise-thrust integrator must not wind up behind a constrained output.
  this.cruise=policy||rearCoast&&safety?0:clamp(this.cruise+(this.throttle-(this.cruise+kp*rateError))*dt,0,c.relativeThrottleLimitPercent);
  if(bearingReference&&rateError<0)this.cruise=Math.min(this.cruise,this.throttle);
  const steering=clamp(turn.desiredYawRateDegS/c.maxYawRateDegS*c.relativeSteeringLimitDeg,-c.relativeSteeringLimitDeg,c.relativeSteeringLimitDeg);
  this.steering+=clamp(steering-this.steering,-c.steeringSlewDegS*dt,c.steeringSlewDegS*dt);
  if(safety||pathHolding||referenceHolding)this.steering=0;
  if(!reference)this.gpsSpeed.trackApplied(this.throttle,dt);
  return {...bearingReference,...(rearCoast?{rearCoast}:{}),safe:true,reason:safety||pathHolding?'holding_distance':reference?'side_tracking':'tracking',status:safety||pathHolding?'holding':'tracking',
   controlMode:'relative_manual',requiredFlightMode:'MANUAL',commandFrame:'BODY_RELATIVE',
   pathFollowActive:pathActive,pathFollowReason:pathActive?'gps_path_follow':pathReady?'speed_feedback_pending':path?.active?'path_reference_unavailable':path?.reason||'disabled',
   guidanceBearingDeg:pathActive?path.headingErrorDeg:this.bearing,
   pathReference:path?{active:path.active,reason:path.reason,pointCount:path.pointCount,pathLengthM:path.pathLengthM,remainingM:path.remainingM,crossTrackErrorM:path.crossTrackErrorM,lookaheadM:path.lookaheadM,desiredSpeedMps:path.desiredSpeedMps,inputUpdatedAt:path.inputUpdatedAt}:null,
   relativeImuControl:true,navigationAvailable:gps.active,navigationReason:gps.active?null:'uwb_imu_only',
   gpsSpeedControlActive:gps.active,gpsSpeedControlReason:gps.reason,
   speedControlMode:gps.active?'gps_speed_closed_loop':'uwb_relative',
   measuredForwardSpeedMps:gps.active?gps.measuredForwardSpeedMps:null,
   speedErrorMps:gps.active?gps.speedErrorMps:null,
   absoluteSpeedObservable:gps.active,forwardSpeedMps:gps.active?gps.desiredSpeedMps:null,
   desiredSpeedMps:gps.active?gps.desiredSpeedMps:null,velocityNed:null,
   targetRadialSpeedMps:null,speedFeedForwardSource:gps.active?'gps_speed_pi':'learned_cruise_thrust',
   distanceM:d,bearingDeg:bearing,controlBearingDeg:this.bearing,rangeErrorM:error,rangeRateMps:this.rangeRate,
   desiredClosingSpeedMps:desiredClosing,relativeApproachLimitMps:approachLimit,brakingClosingLimitMps:brakingLimit,
   brakingActive:braking||Boolean(coastBraking),learnedCruiseThrottlePercent:policy?null:this.cruise,desiredThrottlePercent:requested,
   throttlePercent:this.throttle,steeringDegrees:this.steering,
   holdingDistanceM:holdingDistance,hardStopResumeDistanceM:c.hardStopResumeDistanceM,
   yawRateDegS:turn.desiredYawRateDegS,yawRateRadS:turn.desiredYawRateDegS*Math.PI/180,
   relativeBodyM:{x:d*Math.cos(bearing*Math.PI/180),y:d*Math.sin(bearing*Math.PI/180)}};
 }
}
