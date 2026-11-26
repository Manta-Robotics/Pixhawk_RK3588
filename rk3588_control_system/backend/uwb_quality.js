// Shared veto for observations isolated by the bridge continuity guard.
// Legacy packets without diagnostics retain their existing admission rules.
export function uwbObservationQuarantined(sensor) {
  return ['suspect', 'quarantined', 'recovering'].includes(sensor?.occlusionDiagnostics?.state);
}

export function uwbTargetIdentity(uwb = {}) {
  const sensors = (uwb.sensors || []).filter(s => !uwb.activeReceiverIds?.length || uwb.activeReceiverIds.includes(s.receiverId));
  return JSON.stringify([uwb.streamId ?? null, [...new Set(sensors.map(s => s.tagId ?? null))].sort()]);
}

export function uwbMeasurementUntrusted(uwb = {}) {
  const bad = status => ['suspect', 'rejected', 'quarantined', 'recovering', 'unavailable'].includes(status);
  return bad(uwb.measurementStatus) || (uwb.sensors || []).filter(s => !uwb.activeReceiverIds?.length
    || uwb.activeReceiverIds.includes(s.receiverId)).some(s => s.valid === false || bad(s.measurementStatus) || uwbObservationQuarantined(s));
}

// Raw protection must not wait for smoothing or for a partial DIST to acquire
// an AZ. Complete observations and partial range clocks are independent vetoes.
export function uwbRawProtection(uwb, now, { safetyDistanceM, uwbTimeoutMs,
  receiverFovHalfDeg = 180 } = {}) {
  const finite = value => typeof value === 'number' && Number.isFinite(value);
  const fresh = at => finite(at) && at <= now && now - at <= uwbTimeoutMs;
  const near = distance => finite(distance) && distance >= 0 && distance <= safetyDistanceM;
  let outside = false;
  for (const sensor of uwb.sensors || []) {
    if (fresh(sensor.rawDistanceUpdatedAt) && near(sensor.rawDistanceM)) return 'holding_distance';
    const raw = sensor.rawObservation;
    if (!raw || !fresh(raw.at) || raw.tagId !== sensor.tagId
      || !finite(raw.distanceM) || !finite(raw.azimuthDeg)) continue;
    if (near(raw.distanceM)) return 'holding_distance';
    if (uwb.activeReceiverIds?.length && !uwb.activeReceiverIds.includes(sensor.receiverId)) continue;
    const limit = Math.min(receiverFovHalfDeg, finite(sensor.fovHalfDeg) ? sensor.fovHalfDeg : receiverFovHalfDeg);
    if (Math.abs(((raw.azimuthDeg + 180) % 360 + 360) % 360 - 180) > limit) outside = true;
  }
  return outside ? 'side_target_outside_coverage' : null;
}
