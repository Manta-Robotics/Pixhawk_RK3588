const finite = (value, fallback) => Number.isFinite(value) ? value : fallback;

export function rearCoastOptions(options, controlRateHz) {
  const profile = options?.uwb_only_low_speed;
  // The speed bound and neutral settling time belong to the same calibrated
  // propulsion profile. Older installations keep their configured speed bound.
  const lowSpeed = profile?.enabled === true && [profile.speed_bound_mps, profile.throttle_limit_percent,
    profile.neutral_settle_ms].every(value => Number.isFinite(value) && value > 0)
    ? { speedMps: profile.speed_bound_mps, throttleLimit: Math.min(100, profile.throttle_limit_percent),
      neutralSettleMs: profile.neutral_settle_ms,
      targetDistanceM: Math.max(0, finite(profile.target_distance_m, 0)) }
    : null;
  return {
    enabled: options?.enabled === true,
    coastSeconds: Math.max(0.1, finite(options?.coast_seconds, 1.2)),
    coastOffsetM: Math.max(0, finite(options?.coast_offset_m, 0.03)),
    controlPeriodS: 1 / Math.max(2, Math.min(20, finite(controlRateHz, 10))),
    lowSpeed,
  };
}

function groundSpeed(now, telemetry, config) {
  const fresh = (at, timeout) => Number.isFinite(at) && at <= now && now - at <= timeout;
  const { gps, ekf, position, velocity } = telemetry;
  const speed = Math.hypot(velocity?.vx, velocity?.vy);
  if (Number.isFinite(gps?.fixType) && gps.fixType >= config.minimumGpsFixType
      && fresh(gps.updatedAt, config.navigationTimeoutMs)
      && ekf?.healthy === true && fresh(ekf.updatedAt, config.navigationTimeoutMs)
      && fresh(position?.updatedAt, Math.min(250, config.navigationTimeoutMs))
      && Number.isFinite(velocity?.vx) && Number.isFinite(velocity?.vy)
      && speed <= config.gpsSpeedClosedLoop.maximumObservedSpeedMps) {
    return { speedMps: speed, speedSource: 'ground_velocity' };
  }
  const limit = config.commissioningMode ? config.commissioningSpeedMps : config.maxSpeedMps;
  return { speedMps: Math.min(limit, config.maxSpeedMps), speedSource: 'configured_limit' };
}

export function rearCoastConstraint({ now, telemetry, config, appliedThrottle, motion }) {
  const options = config.rearCoastGuard;
  const profile = options.lowSpeed;
  let speed = groundSpeed(now, telemetry, config);
  let stabilizing = false;
  if (profile) {
    if (speed.speedSource === 'ground_velocity') {
      motion.established = speed.speedMps <= profile.speedMps;
      motion.neutralSince = null;
    } else {
      if (!motion.established) {
        if (motion.neutralSince === null || now < motion.neutralSince) motion.neutralSince = now;
        motion.established = now - motion.neutralSince >= profile.neutralSettleMs;
      }
      if (motion.established) speed = { speedMps: profile.speedMps, speedSource: 'low_speed_profile' };
      else stabilizing = true;
    }
  }
  const { speedMps } = speed;
  const coastDistanceM = options.coastSeconds * speedMps + options.coastOffsetM;
  const margin = Math.max(0.05, finite(config.prediction.measurement_noise_m, 0.12));
  const timeout = config.uwbTimeoutMs / 1000;
  const age = Math.max(0, Math.min(timeout, finite((now - telemetry.uwb.measurementUpdatedAt) / 1000, timeout)));
  const base = config.safetyDistanceM + margin + coastDistanceM;
  const immediateDelay = age + options.controlPeriodS;
  const rampTime = appliedThrottle / config.throttleDecelPercentS;
  const planningDelay = Math.max(timeout, age + rampTime) + options.controlPeriodS;
  const stopDistanceM = base + speedMps * immediateDelay;
  const closeRangeTracking = speed.speedSource === 'low_speed_profile' && profile.targetDistanceM > 0;
  // Keep the tracking reference steady as cruise thrust changes. The age-aware
  // stopping envelope still moves outward and can force an immediate stop.
  const planningDistanceM = closeRangeTracking
    ? Math.max(profile.targetDistanceM, stopDistanceM + speedMps * options.controlPeriodS)
    : base + speedMps * planningDelay;
  return {
    ...speed,
    ...(profile ? { throttleLimit: profile.throttleLimit, stabilizing, closeRangeTracking } : {}),
    coastDistanceM,
    stopDistanceM,
    followingDistanceM: Math.max(config.followingDistanceM, planningDistanceM),
  };
}
