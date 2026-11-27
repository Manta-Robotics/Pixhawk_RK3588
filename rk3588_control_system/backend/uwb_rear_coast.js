const finite = (value, fallback) => Number.isFinite(value) ? value : fallback;

export function rearCoastOptions(options, controlRateHz) {
  return {
    enabled: options?.enabled === true,
    coastSeconds: Math.max(0.1, finite(options?.coast_seconds, 1.2)),
    coastOffsetM: Math.max(0, finite(options?.coast_offset_m, 0.03)),
    controlPeriodS: 1 / Math.max(2, Math.min(20, finite(controlRateHz, 10))),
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

export function rearCoastConstraint({ now, telemetry, config, appliedThrottle }) {
  const options = config.rearCoastGuard;
  const speed = groundSpeed(now, telemetry, config);
  const { speedMps } = speed;
  const coastDistanceM = options.coastSeconds * speedMps + options.coastOffsetM;
  const margin = Math.max(0.05, finite(config.prediction.measurement_noise_m, 0.12));
  const timeout = config.uwbTimeoutMs / 1000;
  const age = Math.max(0, Math.min(timeout, finite((now - telemetry.uwb.measurementUpdatedAt) / 1000, timeout)));
  const base = config.safetyDistanceM + margin + coastDistanceM;
  const immediateDelay = age + options.controlPeriodS;
  const rampTime = appliedThrottle / config.throttleDecelPercentS;
  const planningDelay = Math.max(timeout, age + rampTime) + options.controlPeriodS;
  return {
    ...speed,
    coastDistanceM,
    stopDistanceM: base + speedMps * immediateDelay,
    followingDistanceM: Math.max(config.followingDistanceM, base + speedMps * planningDelay),
  };
}
