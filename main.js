"use strict";

// --- Simulation Parameters ---
const SIM = {
  tickHz: 60,
  vehicleMassKg: 1500,
  wheelRadiusM: 0.33,
  drivetrainEff: 0.90,
  finalDrive: 3.42,
  gearRatios: [0, 3.5, 2.1, 1.4, 1.0, 0.82, 0.68], // index 1..6, 0 is Neutral
  shiftUpRpm: 6400,
  shiftDownRpm: 1500,
  idleRpm: 1200,
  redlineRpm: 8800,
  frontalAreaM2: 2.2,
  dragCoeff: 0.32,
  airDensity: 1.225,
  rollingResistanceCoeff: 0.015,
  engineBrakingCoeff: 0.12,
  maxThrottle: 1.0,
};

// Simple torque curve (approx ICE): peak mid-range, falls near redline and idle
function engineTorqueAtRpm(rpm) {
  const peakTorqueNm = 500; // ~ mid-size turbo 4/6
  const peakRpm = 3500;
  const idle = SIM.idleRpm;
  const red = SIM.redlineRpm;
  if (rpm < idle) rpm = idle;
  if (rpm > red) rpm = red;
  const spread = 2600; // width of torque band
  const x = (rpm - peakRpm) / spread;
  const bell = Math.exp(-x * x);
  const base = 0.55; // baseline fraction outside band
  return (base + 0.45 * bell) * peakTorqueNm;
}

// --- State ---
const state = {
  speedMps: 0,
  gear: 1,
  throttle: 0,
  cruise: { enabled: false, targetMps: 0, integrator: 0 },
  shifting: { active: false, t: 0, duration: 0.2, fromRpm: 0, toRpm: 0, pendingGear: null },
  trans: {
    lastShiftTs: 0,
    minDwellMs: 700,
    lastDirection: 0, // +1 up, -1 down
    bounceActive: false,
    bounceGear: null,
    bounceStart: 0,
    bounceDurationMs: 300,
    bounceCompleted: false,
    lastBounceTime: 0,
    bounceIntervalMs: 200, // ~5x per second
  },
  // New horizontal dashboard state
  dashboard: {
    currentStyle: 'horizontal', // 'original' or 'horizontal'
    gearAnimation: { active: false, fromGear: 1, toGear: 1, progress: 0 },
    alerts: {
      tc: { active: false, flashing: false, flashStart: 0 },
      abs: { active: false, flashing: false, flashStart: 0 }
    },
    boost: { pressure: 0, target: 0 }
  },
};

// --- Utilities ---
function clamp(v, a, b) { return Math.max(a, Math.min(b, v)); }
function mphToMps(v) { return v * 0.44704; }
function kmhToMps(v) { return v / 3.6; }
function mpsToMph(v) { return v / 0.44704; }
function mpsToKmh(v) { return v * 3.6; }

function rpmForGearAtSpeed(gear, speedMps) {
  const wheelOmega = (speedMps / SIM.wheelRadiusM);
  const gearRatio = SIM.gearRatios[gear] * SIM.finalDrive;
  if (!isFinite(gearRatio) || gearRatio <= 0) return SIM.idleRpm;
  const engineOmega = wheelOmega * gearRatio;
  return clamp(engineOmega * 60 / (2 * Math.PI), SIM.idleRpm, SIM.redlineRpm);
}

function currentRpm() {
  if (state.shifting.active) {
    const k = clamp(state.shifting.t / state.shifting.duration, 0, 1);
    return state.shifting.fromRpm + (state.shifting.toRpm - state.shifting.fromRpm) * k;
  }
  let rpm = rpmForGearAtSpeed(state.gear, state.speedMps);
  
  // Apply rev-limiter bounce effect
  if (state.trans.bounceActive && state.gear === state.trans.bounceGear) {
    const now = performance.now();
    if (now - state.trans.bounceStart <= state.trans.bounceDurationMs) {
      if (rpm >= SIM.redlineRpm * 0.998 && now - state.trans.lastBounceTime >= state.trans.bounceIntervalMs) {
        rpm = SIM.redlineRpm - 100; // bounce down 100 rpm
        state.trans.lastBounceTime = now;
      }
    } else {
      state.trans.bounceActive = false;
      state.trans.bounceCompleted = true;
    }
  }
  
  return rpm;
}

function wheelForceFromEngine(rpm, throttle) {
  const torqueNm = engineTorqueAtRpm(rpm) * throttle * SIM.drivetrainEff;
  const gearRatio = SIM.gearRatios[state.gear] * SIM.finalDrive;
  if (!isFinite(gearRatio) || gearRatio <= 0) return 0;
  const wheelTorque = torqueNm * gearRatio;
  return wheelTorque / SIM.wheelRadiusM; // Newtons
}

// Evaluate wheel force for a hypothetical gear (used by kickdown logic)
function wheelForceForGear(speedMps, gear, throttle) {
  const rpmi = rpmForGearAtSpeed(gear, speedMps);
  const torqueNm = engineTorqueAtRpm(rpmi) * throttle * SIM.drivetrainEff;
  const gearRatio = SIM.gearRatios[gear] * SIM.finalDrive;
  if (!isFinite(gearRatio) || gearRatio <= 0) return 0;
  const wheelTorque = torqueNm * gearRatio;
  return wheelTorque / SIM.wheelRadiusM;
}

function resistiveForces(speed) {
  const v = speed;
  const F_roll = SIM.rollingResistanceCoeff * SIM.vehicleMassKg * 9.81;
  const F_drag = 0.5 * SIM.airDensity * SIM.frontalAreaM2 * SIM.dragCoeff * v * v;
  return F_roll + F_drag;
}

function engineBrakingForce(rpm) {
  // proportional to rpm when throttle closed
  const frac = (rpm - SIM.idleRpm) / (SIM.redlineRpm - SIM.idleRpm);
  return clamp(frac, 0, 1) * SIM.engineBrakingCoeff * SIM.vehicleMassKg;
}

function chooseGearSmart() {
  if (state.shifting.active) return;
  // Prevent rapid oscillation: dwell time after each shift
  const now = performance.now();
  if (now - state.trans.lastShiftTs < state.trans.minDwellMs) return;
  
  // If in Neutral and we want to accelerate, engage 1st gear immediately
  if (state.gear === 0 && state.cruise.enabled && state.cruise.targetMps > 0) {
    // Coming out of Neutral - engage 1st gear
    state.shifting.active = true;
    state.shifting.t = 0;
    state.shifting.pendingGear = 1;
    state.shifting.fromRpm = SIM.idleRpm;
    state.shifting.toRpm = rpmForGearAtSpeed(1, state.speedMps);
    state.trans.lastShiftTs = now;
    state.trans.lastDirection = 1;
    if (state.dashboard.currentStyle === 'horizontal') {
      triggerGearAnimation(0, 1);
    }
    return;
  }
  
  // If target is 0 and we're already stopped, stay in Neutral (don't select gears)
  if (state.cruise.targetMps === 0 && state.speedMps === 0) {
    return;
  }
  
  // Determine intent
  const accelMode = state.cruise.enabled && (state.speedMps < state.cruise.targetMps - mphToMps(1));
  const decelMode = state.cruise.enabled && (state.speedMps > state.cruise.targetMps + mphToMps(1));

  let bestGear = state.gear;

  if (accelMode) {
    // Kickdown logic: choose the gear that delivers the highest wheel force at WOT
    let bestForce = -Infinity;
    let forceGear = state.gear;
    for (let g = 1; g < SIM.gearRatios.length; g++) {
      const rpmi = rpmForGearAtSpeed(g, state.speedMps);
      if (rpmi > SIM.redlineRpm * 0.99) continue; // avoid over-rev
      const Fi = wheelForceForGear(state.speedMps, g, 1);
      if (Fi > bestForce) { bestForce = Fi; forceGear = g; }
    }
    const rpmCurr = rpmForGearAtSpeed(state.gear, state.speedMps);
    const upshiftRpm = SIM.redlineRpm * 0.999; // hold to true redline
    if (forceGear < state.gear) {
      // Immediate downshift (kickdown) to maximize acceleration
      bestGear = forceGear;
      // If multiple-downshift is best, allow skipping a gear
    } else if (forceGear > state.gear && rpmCurr >= upshiftRpm) {
      // Only upshift when we're very near redline
      // If bounce is armed and not completed yet in 1st, delay the upshift until bounce window lapses
      if (state.gear === 1 && state.trans.bounceActive && !state.trans.bounceCompleted) {
        bestGear = state.gear; // hold to allow bounce
      } else {
        bestGear = state.gear + 1;
      }
    } else {
      bestGear = state.gear;
    }
  } else if (decelMode || (state.cruise.targetMps === 0 && state.speedMps > 0)) {
    // Choose gear that keeps RPM high for strong engine braking (around 4000 rpm)
    // This also handles decelerating to 0 - downshift through gears as speed decreases
    const targetRpm = 3800;
    let bestDist = Infinity;
    for (let g = 1; g < SIM.gearRatios.length; g++) {
      const rpmi = rpmForGearAtSpeed(g, state.speedMps);
      if (rpmi < SIM.idleRpm) continue; // Skip gears that would put us below idle
      const dist = Math.abs(rpmi - targetRpm);
      // prefer higher RPM when close
      const score = dist - rpmi * 0.001;
      if (score < bestDist) { bestDist = score; bestGear = g; }
    }
    // Don't allow Neutral during deceleration - only when fully stopped
    if (bestGear === 0 && state.speedMps > 0) {
      bestGear = 1; // Stay in at least 1st gear while moving
    }
  } else {
    // Cruising: maintain band 2200–6800
    const rpmi = rpmForGearAtSpeed(state.gear, state.speedMps);
    if (rpmi < 2200 && state.gear > 1) bestGear = state.gear - 1;
    if (rpmi > 6800 && state.gear < SIM.gearRatios.length - 1) bestGear = state.gear + 1;
  }

    if (bestGear !== state.gear) {
    state.shifting.active = true;
    state.shifting.t = 0;
    state.shifting.pendingGear = bestGear;
    state.shifting.fromRpm = rpmForGearAtSpeed(state.gear, state.speedMps);
    state.shifting.toRpm = rpmForGearAtSpeed(bestGear, state.speedMps);
    state.trans.lastShiftTs = now;
    state.trans.lastDirection = Math.sign(bestGear - state.gear);
    // Trigger UI gear animation immediately when a shift is commanded
    if (state.dashboard.currentStyle === 'horizontal') {
      triggerGearAnimation(state.gear, bestGear);
    }
    // If we are upshifting from 1st under acceleration, arm rev-limiter bounce for current gear
    if (bestGear > state.gear && state.gear === 1) {
      state.trans.bounceActive = true;
      state.trans.bounceGear = 1;
      state.trans.bounceStart = now;
        state.trans.bounceCompleted = false;
    }
  }
}

// --- Cruise control (PI) ---
const cruise = {
  kp: 0.55,
  ki: 0.18,
  kd: 0.25,
  aw: 1.5, // anti-windup back-calculation gain
  prevError: 0,
  update(targetMps, dt) {
    const error = clamp(targetMps - state.speedMps, -50, 50);
    const dError = (error - this.prevError) / Math.max(1e-3, dt);

    // Feed-forward throttle to hold target against resistances
    const Fff = resistiveForces(targetMps);
    const rpm = currentRpm();
    const maxEngineForce = Math.max(1, wheelForceFromEngine(rpm, 1));
    const u_ff = clamp(Fff / maxEngineForce, 0, 0.9);

    // PI+D
    state.cruise.integrator = clamp(state.cruise.integrator + error * dt, -40, 80);
    let u_raw = u_ff + this.kp * error + this.ki * state.cruise.integrator + this.kd * dError;

    // Saturate and anti-windup back-calculation
    const u_sat = clamp(u_raw, 0, 1);
    const backCalc = (u_sat - u_raw) * this.aw;
    state.cruise.integrator += backCalc * dt;

    this.prevError = error;
    return u_sat;
  }
};

// --- Rendering ---
const speedUnitEl = document.getElementById('speedUnit');
const speedTextEl = document.getElementById('speedText');
const rpmTextEl = document.getElementById('rpmText');
const speedGageEl = document.getElementById('speed-gage-movement');
const rpmGageEl = document.getElementById('rpm-gage-movement');
const gearBadgeTextEl = document.getElementById('gearText');

// Horizontal dashboard elements
const horizontalRpmTextEl = document.getElementById('horizontalRpmText');
const horizontalSpeedTextEl = document.getElementById('horizontalSpeedText');
const tachometerMovementEl = document.getElementById('tachometerMovement');
const gearCurrentEl = document.getElementById('gearCurrent');
const gearLeftEl = document.getElementById('gearLeft');
const gearRightEl = document.getElementById('gearRight');
const tcAlertEl = document.getElementById('tcAlert');
const absAlertEl = document.getElementById('absAlert');
const boostMovementEl = document.getElementById('boostMovement');

const SPEED_MAX_MPH = 160; // slider range
const RPM_MAX = 8000; // design example

const rpmFormatter = new Intl.NumberFormat('en-US');

function gearToOrdinal(n) {
  const suffix = (n % 10 === 1 && n % 100 !== 11) ? 'st'
    : (n % 10 === 2 && n % 100 !== 12) ? 'nd'
    : (n % 10 === 3 && n % 100 !== 13) ? 'rd'
    : 'th';
  return `${n}${suffix}`;
}

function gearToNumber(n) {
  return n > 0 ? n.toString() : 'N';
}


// --- Gear Animation System ---
function updateGearAnimation(dt) {
  if (!state.dashboard.gearAnimation.active) return;
  
  const anim = state.dashboard.gearAnimation;
  anim.progress = Math.min(1, anim.progress + dt / 0.2); // 200ms animation
  
  if (anim.progress >= 1) {
    anim.active = false;
    anim.progress = 0;
  }
}

function triggerGearAnimation(fromGear, toGear) {
  if (state.dashboard.currentStyle !== 'horizontal') return;
  
  state.dashboard.gearAnimation = {
    active: true,
    fromGear: fromGear,
    toGear: toGear,
    progress: 0
  };
}

// --- Alert System ---
function updateAlerts(dt) {
  const now = performance.now();
  const alerts = state.dashboard.alerts;
  
  // Check for rapid acceleration (TC)
  const speedDiff = state.cruise.targetMps - state.speedMps;
  const rapidAccel = state.cruise.enabled && speedDiff > mphToMps(80) && state.throttle > 0.5;
  
  if (rapidAccel && !alerts.tc.flashing) {
    alerts.tc.flashing = true;
    alerts.tc.flashStart = now;
  } else if (!rapidAccel && alerts.tc.flashing) {
    // Stop TC flashing immediately when not rapidly accelerating
    alerts.tc.flashing = false;
  }
  
  // Check for rapid deceleration (ABS)
  const rapidDecel = state.cruise.enabled && speedDiff < -mphToMps(80);
  
  if (rapidDecel && !alerts.abs.flashing) {
    alerts.abs.flashing = true;
    alerts.abs.flashStart = now;
  } else if (!rapidDecel && alerts.abs.flashing && now - alerts.abs.flashStart > 300) {
    alerts.abs.flashing = false;
  }
}

// --- Boost Simulation ---
function updateBoost(dt) {
  const rpm = currentRpm();
  const throttle = state.throttle;
  
  // Simple boost simulation based on RPM and throttle with 5% resting state
  const targetBoost = throttle > 0.3 ? Math.min(1, (rpm - 2000) / 4000) * throttle : 0.05;
  
  // Smooth boost changes
  const boostRate = 2.0; // boost per second
  const diff = targetBoost - state.dashboard.boost.target;
  state.dashboard.boost.target += Math.sign(diff) * Math.min(Math.abs(diff), boostRate * dt);
  state.dashboard.boost.pressure = state.dashboard.boost.target;
}





function render() {
  const rpm = currentRpm();
  const mph = mpsToMph(state.speedMps);
  const speedDisplay = mph;
  const speedUnits = 'mph';

  if (state.dashboard.currentStyle === 'original') {
    renderOriginalStyle(rpm, speedDisplay, speedUnits);
  } else {
    renderHorizontalStyle(rpm, speedDisplay, speedUnits);
  }
}

function renderOriginalStyle(rpm, speedDisplay, speedUnits) {
  // Update gear and texts
  gearBadgeTextEl.textContent = state.gear > 0 ? gearToOrdinal(state.gear) : 'N';
  speedTextEl.textContent = Math.round(speedDisplay).toString();
  // RPM display as thousands with one decimal, truncated
  const rpmThousands = Math.floor(rpm / 100) / 10; // truncate to 0.1
  rpmTextEl.textContent = rpmThousands.toFixed(1);
  speedUnitEl.textContent = speedUnits;

  // Update gage widths based on dial-frame data-width (default 500)
  const speedBox = document.querySelector('#dial-speed .dial-frame');
  const rpmBox = document.querySelector('#dial-rpm .dial-frame');
  const pxMaxSpeed = parseFloat(speedBox?.dataset.width || '500');
  const pxMaxRpm = parseFloat(rpmBox?.dataset.width || '500');
  const speedT = clamp(speedDisplay / SPEED_MAX_MPH, 0, 1);
  const rpmT = clamp(rpm / RPM_MAX, 0, 1);
  speedGageEl.style.width = (pxMaxSpeed * speedT) + 'px';
  rpmGageEl.style.width = (pxMaxRpm * rpmT) + 'px';
}

function renderHorizontalStyle(rpm, speedDisplay, speedUnits) {
  // Update tachometer
  const tachometerMovement = document.getElementById('tachometerMovement');
  const horizontalRpmText = document.getElementById('horizontalRpmText');
  const rpmThousands = Math.floor(rpm / 100) / 10;
  
  // Check for redline at 7k RPM
  const isRedline = rpm >= 7000;
  tachometerMovement.classList.toggle('redline', isRedline);
  
  // Update RPM text color based on redline
  horizontalRpmText.style.color = isRedline ? '#fff' : '#000';
  
  // Update tachometer width - full range to redline (8800 RPM)
  // Use full gauge width of 918px to allow gauge to reach the end
  const rpmT = clamp(rpm / SIM.redlineRpm, 0, 1);
  const maxGaugeWidth = 918; // Full gauge width to allow travel to end
  const currentWidth = maxGaugeWidth * rpmT;
  tachometerMovement.style.width = currentWidth + 'px';
  horizontalRpmText.textContent = rpmThousands.toFixed(1);
  
  // Update speed display
  const horizontalSpeedText = document.getElementById('horizontalSpeedText');
  horizontalSpeedText.textContent = Math.round(speedDisplay).toString();
  
  // Update gear display
  renderGearDisplay();
  
  // Update alerts
  renderAlerts();
  
  // Update boost meter
  renderBoostMeter();
}

function renderGearDisplay() {
  const gearCurrent = document.getElementById('gearCurrent');
  const gearLeft = document.getElementById('gearLeft');
  const gearRight = document.getElementById('gearRight');
  
  const currentGear = state.gear;
  const leftGear = Math.max(0, currentGear - 1);
  const rightGear = Math.min(6, currentGear + 1);

  // Default labels
  gearCurrent.textContent = gearToNumber(currentGear);
  
  // Hide side gears for testing
  gearLeft.style.opacity = '0';
  gearLeft.textContent = '';
  gearRight.style.opacity = '0';
  gearRight.textContent = '';

  // Normalize positioning: anchor all to center with left:50%
  gearCurrent.style.left = '50%';
  gearLeft.style.left = '50%';
  gearRight.style.left = '50%';
  gearRight.style.right = 'auto';

  // Slot offset in px (exaggerated spacing for more motion)
  const SLOT_PX = 200;

  // Positions - note: all start from center anchor (left: 50%)
  // -50% centers the element, then we add the slot offset
  const pos = {
    left: `translateX(calc(-50% - ${SLOT_PX}px)) scale(0.5)`,
    center: `translateX(-50%) scale(1)`,
    right: `translateX(calc(-50% + ${SLOT_PX}px)) scale(0.5)`
  };

  if (state.dashboard.gearAnimation.active) {
    const anim = state.dashboard.gearAnimation;
    let t = Math.min(1, Math.max(0, anim.progress));

    // smoother easing for more fluid animation
    const te = 1 - Math.pow(1 - t, 2); // easeOutQuad - smoother than cubic

    if (anim.toGear > anim.fromGear) {
      // Upshift: only animate the current (center) gear position/scale; keep sides fixed
      // current: center -> slight left nudge (reduce movement by 80%)
      const offsetPx = te * SLOT_PX * 0.2; // 80% reduction = 20% of original
      gearCurrent.style.transform = `translateX(calc(-50% - ${offsetPx}px)) scale(${1 - te * 0.5})`;
      gearCurrent.style.color = te < 0.8 ? '#fff' : '#666';

      // Hide side gears for testing
      gearRight.style.opacity = '0';
      gearRight.textContent = '';
      gearLeft.style.opacity = '0';
      gearLeft.textContent = '';
    } else {
      // Downshift: only animate current gear; keep sides fixed
      // current: center -> slight right nudge (reduce movement by 80%)
      const offsetPx = te * SLOT_PX * 0.2; // 80% reduction = 20% of original
      gearCurrent.style.transform = `translateX(calc(-50% + ${offsetPx}px)) scale(${1 - te * 0.5})`;
      gearCurrent.style.color = te < 0.8 ? '#fff' : '#666';

      // Hide side gears for testing
      gearLeft.style.opacity = '0';
      gearLeft.textContent = '';
      gearRight.style.opacity = '0';
      gearRight.textContent = '';
    }
  } else {
    // Reset transforms
    gearCurrent.style.transform = pos.center;
    gearCurrent.style.color = '#fff';
    
    // Hide side gears for testing
    gearLeft.style.opacity = '0';
    gearRight.style.opacity = '0';
  }
}

function renderAlerts() {
  const tcAlert = document.getElementById('tcAlert');
  const absAlert = document.getElementById('absAlert');
  const alerts = state.dashboard.alerts;
  
  // Update TC alert
  tcAlert.classList.toggle('active', alerts.tc.flashing);
  tcAlert.classList.toggle('flashing', alerts.tc.flashing);
  
  // Update ABS alert
  absAlert.classList.toggle('active', alerts.abs.flashing);
  absAlert.classList.toggle('flashing', alerts.abs.flashing);
}

function renderBoostMeter() {
  const boostMovement = document.getElementById('boostMovement');
  const boostPressure = state.dashboard.boost.pressure;
  
  // Update boost meter width (0-212px range for the movement area, leaving space for ticks)
  boostMovement.style.width = (212 * boostPressure) + 'px';
}

// --- Simulation step ---
function step(dt) {
  const rpm = currentRpm();
  const previousGear = state.gear;

  // Gear shifting
  chooseGearSmart();
  
  // Trigger gear animation if gear changed
  if (state.gear !== previousGear && state.dashboard.currentStyle === 'horizontal') {
    triggerGearAnimation(previousGear, state.gear);
  }

  // Update dashboard systems
  updateGearAnimation(dt);
  updateAlerts(dt);
  updateBoost(dt);

  // Cruise throttle or manual decay
  if (state.cruise.enabled) {
    if (state.cruise.targetMps === 0) {
      // When target is 0, throttle off completely
      state.throttle = clamp(state.throttle - dt * 2, 0, 1);
    } else {
      const u = cruise.update(state.cruise.targetMps, dt);
      // Smooth throttle rate to avoid oscillation/overshoot
      const alpha = 1 - Math.exp(-dt * 5);
      let uCmd = u;
      // If we are clearly accelerating toward a higher target, command WOT
      const accelerating = state.cruise.enabled && (state.speedMps < state.cruise.targetMps - mphToMps(10));
      if (accelerating) uCmd = 1;
      state.throttle = clamp(state.throttle + (uCmd - state.throttle) * alpha, 0, 1);
    }
  } else {
    state.throttle = clamp(state.throttle - dt * 0.3, 0, 1);
  }
  
  // Clamp speed to 0 (don't go negative)
  if (state.speedMps <= 0.01) {
    state.speedMps = 0;
  }
  
  // Only set gear to Neutral when target speed is 0 AND we're at zero speed
  if (state.speedMps === 0 && state.cruise.targetMps === 0 && state.gear !== 0) {
    state.gear = 0; // Neutral
  }

  // Forces
  let F_engine = wheelForceFromEngine(rpm, state.throttle);
  if (state.shifting.active) {
    // During shift, clutch in: no torque to wheels
    F_engine = 0;
    state.shifting.t += dt;
    if (state.shifting.t >= state.shifting.duration) {
      // commit new gear and end shift
      if (state.shifting.pendingGear != null) {
        state.gear = state.shifting.pendingGear;
      }
      state.shifting.active = false;
      state.shifting.pendingGear = null;
      state.shifting.t = 0;
      // small throttle smoothing penalty after shift to discourage rapid reselection
      state.throttle = Math.min(state.throttle, 0.6);
    }
  }
  const F_resist = resistiveForces(state.speedMps);
  // Service braking - apply strong braking when target is 0 (but only if moving)
  let F_serviceBrake = 0;
  if (state.cruise.enabled) {
    if (state.cruise.targetMps === 0 && state.speedMps > 0) {
      // When target is 0 and we're moving, apply braking all the way to zero
      F_serviceBrake = state.speedMps * 2000; // Reduced braking force (60% reduction from 5000)
    } else if (state.cruise.targetMps > 0) {
      // Normal braking when above target (only if target > 0)
      const threshold = mphToMps(3);
      const delta = state.speedMps - state.cruise.targetMps - threshold;
      if (delta > 0) {
        const SERVICE_BRAKE_GAIN = 1000;
        F_serviceBrake = SERVICE_BRAKE_GAIN * delta;
      }
    }
  }
  const F_engineBrake = state.throttle < 0.02 ? engineBrakingForce(rpm) : 0;
  const F_net = F_engine - F_resist - F_engineBrake - F_serviceBrake;
  const accel = F_net / SIM.vehicleMassKg;

  // Integrate speed
  state.speedMps = Math.max(0, state.speedMps + accel * dt);
}

// --- Loop ---
let lastTs = performance.now();
function loop(ts) {
  const dt = Math.min(0.1, (ts - lastTs) / 1000);
  lastTs = ts;
  for (let i=0;i<1;i++) step(dt);
  render();
  requestAnimationFrame(loop);
}

// --- UI: Set speed slider ---
const setSpeedSlider = document.getElementById('setSpeedSlider');
const setSpeedText = document.getElementById('setSpeedText');
setSpeedText.textContent = setSpeedSlider.value;

setSpeedSlider.addEventListener('input', () => {
  const targetSpeed = parseInt(setSpeedSlider.value, 10);
  setSpeedText.textContent = targetSpeed;
  state.cruise.targetMps = mphToMps(targetSpeed);
  
  // Always enable cruise control (it handles braking when target is 0)
  state.cruise.enabled = true;
  
  // When set to 0, go to Neutral immediately if stopped
  if (targetSpeed === 0) {
    if (state.speedMps <= 0.01) {
      state.gear = 0; // Neutral
    }
  }
  // chooseGearSmart() will handle engaging gears when target > 0
});


// Initial state: Neutral, 0 mph
state.cruise.enabled = true;
state.cruise.targetMps = 0;
state.speedMps = 0;
state.throttle = 0;
state.gear = 0; // Neutral

// Scale stage to 80% of window width proportionally
const stage = document.querySelector('.stage');
const stageWrapper = document.querySelector('.stage-wrapper');
const originalWidth = 1440;
const originalHeight = 800;

function updateStageScale() {
  const windowWidth = window.innerWidth;
  const paddingPercent = 0.10; // 10% padding on each side
  const availableWidth = windowWidth * (1 - 2 * paddingPercent); // 80% of window width
  const baseScale = availableWidth / originalWidth;
  const scale = Math.min(baseScale * 1.69, 1); // 69% larger (30% + 30% more), but don't exceed 100%
  
  stage.style.width = originalWidth + 'px';
  stage.style.height = originalHeight + 'px';
  stage.style.transform = `scale(${scale})`;
  stage.style.transformOrigin = 'center center';
}

updateStageScale();
window.addEventListener('resize', updateStageScale);

// Kickoff
requestAnimationFrame(loop);


