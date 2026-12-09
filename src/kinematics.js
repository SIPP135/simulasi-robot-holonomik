// Complete Kinematics, Frame Transform, Saturation & Polytope Engine for Tri-Base 3-Wheel Omni Robot
// Derived directly from SolidWorks assembly: Tri base.STEP (r = 54.50 mm, L = 199.0541 mm, alpha = [0, 120, 240] deg)

export const DEFAULT_CAD_PARAMS = {
  r: 0.0545,            // Outer passive-roller contact radius (m) = 54.50 mm
  L: 0.1990541,         // Radial distance from 3-shaft intersection to wheel midplane (m) = 199.0541 mm
  alphasDeg: [0, 120, 240], // Wheel azimuth angles in Body frame {B} (+x_B = Front Apex, +y_B = Left, +z_B = Up)
  omegaMax: 20.0,       // Wheel angular speed limit (rad/s) ~ 191.0 RPM
};

export function deg2rad(deg) {
  return (deg * Math.PI) / 180.0;
}

export function rad2deg(rad) {
  return (rad * 180.0) / Math.PI;
}

export function wrapAnglePi(angle) {
  let a = (angle + Math.PI) % (2 * Math.PI);
  if (a < 0) a += 2 * Math.PI;
  return a - Math.PI;
}

/**
 * Rotation matrix R(psi) mapping Body Twist -> Earth Velocity: eta_dot = R(psi) * xi_B
 */
export function getRotationMatrixBodyToEarth(psi) {
  const c = Math.cos(psi);
  const s = Math.sin(psi);
  return [
    [c, -s, 0],
    [s,  c, 0],
    [0,  0, 1],
  ];
}

/**
 * Inverse rotation R^T(psi) mapping Earth Velocity -> Body Twist: xi_B = R^T(psi) * eta_dot
 */
export function getRotationMatrixEarthToBody(psi) {
  const c = Math.cos(psi);
  const s = Math.sin(psi);
  return [
    [ c, s, 0],
    [-s, c, 0],
    [ 0, 0, 1],
  ];
}

export function mat3Vec3(M, v) {
  return [
    M[0][0] * v[0] + M[0][1] * v[1] + M[0][2] * v[2],
    M[1][0] * v[0] + M[1][1] * v[1] + M[1][2] * v[2],
    M[2][0] * v[0] + M[2][1] * v[1] + M[2][2] * v[2],
  ];
}

export function mat3Mul(A, B) {
  const C = [
    [0, 0, 0],
    [0, 0, 0],
    [0, 0, 0],
  ];
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      C[i][j] = A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j];
    }
  }
  return C;
}

export function invert3x3(M) {
  const [a, b, c] = M[0];
  const [d, e, f] = M[1];
  const [g, h, i] = M[2];

  const A = e * i - f * h;
  const B = -(d * i - f * g);
  const C = d * h - e * g;
  const D = -(b * i - c * h);
  const E = a * i - c * g;
  const F = -(a * h - b * g);
  const G = b * f - c * e;
  const H = -(a * f - c * d);
  const I = a * e - b * d;

  const det = a * A + b * B + c * C;
  if (Math.abs(det) < 1e-12) {
    return { inv: null, det };
  }
  const invDet = 1.0 / det;
  return {
    det,
    inv: [
      [A * invDet, D * invDet, G * invDet],
      [B * invDet, E * invDet, H * invDet],
      [C * invDet, F * invDet, I * invDet],
    ],
  };
}

export function frobeniusDiffIdentity(M) {
  let sumSq = 0;
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      const target = i === j ? 1.0 : 0.0;
      const d = M[i][j] - target;
      sumSq += d * d;
    }
  }
  return Math.sqrt(sumSq);
}

/**
 * Build Inverse Kinematics matrix J_IK (omega = J_IK * xi_B)
 * and Forward Kinematics matrix J_FK = J_IK^-1 (xi_B = J_FK * omega)
 */
export function buildKinematicsMatrices(params = DEFAULT_CAD_PARAMS) {
  const { r, L, alphasDeg } = params;
  const alphas = alphasDeg.map(deg2rad);
  const invR = 1.0 / r;

  const J_IK = alphas.map((a) => [
    -Math.sin(a) * invR,
     Math.cos(a) * invR,
     L * invR,
  ]);

  const { inv: J_FK, det } = invert3x3(J_IK);
  const productIKFK = J_FK ? mat3Mul(J_FK, J_IK) : null;
  const identityError = productIKFK ? frobeniusDiffIdentity(productIKFK) : Infinity;

  return {
    J_IK,
    J_FK,
    detJ_IK: det,
    identityError,
    alphasRad: alphas,
  };
}

export function bodyToEarthVelocity(xiB, psi) {
  return mat3Vec3(getRotationMatrixBodyToEarth(psi), xiB);
}

export function earthToBodyVelocity(etaDot, psi) {
  return mat3Vec3(getRotationMatrixEarthToBody(psi), etaDot);
}

export function inverseKinematics(xiB, params = DEFAULT_CAD_PARAMS) {
  const { J_IK } = buildKinematicsMatrices(params);
  return mat3Vec3(J_IK, xiB);
}

export function forwardKinematics(omegaVec, params = DEFAULT_CAD_PARAMS) {
  const { J_FK } = buildKinematicsMatrices(params);
  if (!J_FK) return [0, 0, 0];
  return mat3Vec3(J_FK, omegaVec);
}

/**
 * Apply wheel speed limiters |omega_i| <= omegaMax under 4 selectable engineering strategies:
 * - "uniform": Norm-preserving proportional scaling (preserves exact twist vector direction & curvature)
 * - "clamp": Naive per-wheel hard clipping (distorts motion direction when saturated)
 * - "rot_priority": Prioritizes angular velocity omega_B, scales translation uniformly in remaining headroom
 * - "trans_priority": Prioritizes translation (vx_B, vy_B), allocates remaining headroom to omega_B
 * - "none": Unclamped theoretical reference
 */
export function applyWheelSpeedLimit(omegaRaw, xiBCmd, mode = "uniform", params = DEFAULT_CAD_PARAMS) {
  const { omegaMax, r, L } = params;
  const maxAbs = Math.max(Math.abs(omegaRaw[0]), Math.abs(omegaRaw[1]), Math.abs(omegaRaw[2]));
  const saturationRatio = omegaMax > 0 ? maxAbs / omegaMax : 0;
  const isSaturated = saturationRatio > 1.0 + 1e-9;

  if (mode === "none" || !isSaturated) {
    return {
      omegaLimited: [...omegaRaw],
      saturationRatio,
      isSaturated: mode === "none" ? false : isSaturated,
      scaleFactor: 1.0,
    };
  }

  if (mode === "uniform") {
    const scale = 1.0 / saturationRatio;
    return {
      omegaLimited: omegaRaw.map((w) => w * scale),
      saturationRatio,
      isSaturated: true,
      scaleFactor: scale,
    };
  }

  if (mode === "clamp") {
    return {
      omegaLimited: omegaRaw.map((w) => Math.max(-omegaMax, Math.min(omegaMax, w))),
      saturationRatio,
      isSaturated: true,
      scaleFactor: 1.0 / saturationRatio,
    };
  }

  // Decompose into rotational and translational wheel components
  const omegaRotRaw = (L / r) * xiBCmd[2];
  const omegaTransRaw = omegaRaw.map((w) => w - omegaRotRaw);

  if (mode === "rot_priority") {
    const omegaRot = Math.max(-omegaMax, Math.min(omegaMax, omegaRotRaw));
    let sMax = 1.0;
    for (let i = 0; i < 3; i++) {
      const wt = omegaTransRaw[i];
      if (wt > 1e-9) {
        sMax = Math.min(sMax, Math.max(0, (omegaMax - omegaRot) / wt));
      } else if (wt < -1e-9) {
        sMax = Math.min(sMax, Math.max(0, (-omegaMax - omegaRot) / wt));
      }
    }
    return {
      omegaLimited: omegaTransRaw.map((wt) => omegaRot + sMax * wt),
      saturationRatio,
      isSaturated: true,
      scaleFactor: sMax,
    };
  }

  if (mode === "trans_priority") {
    const maxTrans = Math.max(
      Math.abs(omegaTransRaw[0]),
      Math.abs(omegaTransRaw[1]),
      Math.abs(omegaTransRaw[2])
    );
    const sTrans = maxTrans > omegaMax ? omegaMax / maxTrans : 1.0;
    const wtScaled = omegaTransRaw.map((wt) => wt * sTrans);
    let rScale = 1.0;
    if (Math.abs(omegaRotRaw) > 1e-9) {
      for (let i = 0; i < 3; i++) {
        if (omegaRotRaw > 0) {
          rScale = Math.min(rScale, Math.max(0, (omegaMax - wtScaled[i]) / omegaRotRaw));
        } else {
          rScale = Math.min(rScale, Math.max(0, (-omegaMax - wtScaled[i]) / omegaRotRaw));
        }
      }
    }
    return {
      omegaLimited: wtScaled.map((wt) => wt + rScale * omegaRotRaw),
      saturationRatio,
      isSaturated: true,
      scaleFactor: sTrans,
    };
  }

  return {
    omegaLimited: [...omegaRaw],
    saturationRatio,
    isSaturated: false,
    scaleFactor: 1.0,
  };
}

/**
 * Full end-to-end kinematic step evaluation & reconstruction diagnostics
 */
export function evaluateKinematicPipeline({
  inputFrame = "body", // "body" or "earth"
  cmd = [0, 0, 0],     // [vx, vy, omega] in chosen frame
  psi = 0,             // Current heading rad
  limitMode = "uniform",
  params = DEFAULT_CAD_PARAMS,
}) {
  const mats = buildKinematicsMatrices(params);
  const xiBCmd = inputFrame === "earth" ? earthToBodyVelocity(cmd, psi) : [...cmd];
  const etaDotCmd = inputFrame === "earth" ? [...cmd] : bodyToEarthVelocity(xiBCmd, psi);

  // 1. Inverse Kinematics (Unclamped)
  const omegaRaw = mat3Vec3(mats.J_IK, xiBCmd);

  // 2. Unclamped FK Reconstruction (Pure algebraic consistency check)
  const xiBReconstructedRaw = mats.J_FK ? mat3Vec3(mats.J_FK, omegaRaw) : [0, 0, 0];
  const etaDotReconstructedRaw = bodyToEarthVelocity(xiBReconstructedRaw, psi);

  const rawReconstructionErrorL2 = Math.hypot(
    xiBReconstructedRaw[0] - xiBCmd[0],
    xiBReconstructedRaw[1] - xiBCmd[1],
    xiBReconstructedRaw[2] - xiBCmd[2]
  );

  // 3. Apply Wheel Speed Saturation
  const sat = applyWheelSpeedLimit(omegaRaw, xiBCmd, limitMode, params);
  const omegaActual = sat.omegaLimited;

  // Also compute uniform & clamp side-by-side for instant pedagogical comparison!
  const satUniform = applyWheelSpeedLimit(omegaRaw, xiBCmd, "uniform", params);
  const satClamp = applyWheelSpeedLimit(omegaRaw, xiBCmd, "clamp", params);

  // 4. Actual FK Velocity Reconstruction
  const xiBActual = mats.J_FK ? mat3Vec3(mats.J_FK, omegaActual) : [0, 0, 0];
  const etaDotActual = bodyToEarthVelocity(xiBActual, psi);

  const xiBClamp = mats.J_FK ? mat3Vec3(mats.J_FK, satClamp.omegaLimited) : [0, 0, 0];

  // Compute linear translation direction distortion (in degrees)
  const vCmdMag = Math.hypot(xiBCmd[0], xiBCmd[1]);
  const vActMag = Math.hypot(xiBActual[0], xiBActual[1]);
  const vClampMag = Math.hypot(xiBClamp[0], xiBClamp[1]);

  let headingDistortionDeg = 0.0;
  if (vCmdMag > 1e-6 && vActMag > 1e-6) {
    const cosAng = Math.max(
      -1,
      Math.min(1, (xiBCmd[0] * xiBActual[0] + xiBCmd[1] * xiBActual[1]) / (vCmdMag * vActMag))
    );
    headingDistortionDeg = rad2deg(Math.acos(cosAng));
  }

  let clampDistortionDeg = 0.0;
  if (vCmdMag > 1e-6 && vClampMag > 1e-6) {
    const cosAng = Math.max(
      -1,
      Math.min(1, (xiBCmd[0] * xiBClamp[0] + xiBCmd[1] * xiBClamp[1]) / (vCmdMag * vClampMag))
    );
    clampDistortionDeg = rad2deg(Math.acos(cosAng));
  }

  // Twist 3D cosine angle error (including omega*L scaled twist space)
  const twistCmdNorm = Math.hypot(xiBCmd[0], xiBCmd[1], params.L * xiBCmd[2]);
  const twistActNorm = Math.hypot(xiBActual[0], xiBActual[1], params.L * xiBActual[2]);
  let twistAngleErrorDeg = 0.0;
  if (twistCmdNorm > 1e-6 && twistActNorm > 1e-6) {
    const dot =
      xiBCmd[0] * xiBActual[0] +
      xiBCmd[1] * xiBActual[1] +
      params.L * xiBCmd[2] * (params.L * xiBActual[2]);
    twistAngleErrorDeg = rad2deg(Math.acos(Math.max(-1, Math.min(1, dot / (twistCmdNorm * twistActNorm)))));
  }

  // 5. Per-wheel local kinematics (active traction roll vs passive omni-roller free slip)
  const wheelKinematics = mats.alphasRad.map((alpha, idx) => {
    const posB = [params.L * Math.cos(alpha), params.L * Math.sin(alpha)];
    // Chassis velocity at wheel i contact point in {B}: v_Pi = v_B + omega_B x p_i
    const vPiB = [
      xiBActual[0] - xiBActual[2] * posB[1],
      xiBActual[1] + xiBActual[2] * posB[0],
    ];
    const tHat = [-Math.sin(alpha), Math.cos(alpha)]; // Active rolling unit vector
    const rHat = [Math.cos(alpha), Math.sin(alpha)];  // Radial shaft / passive roller slip direction
    const vRoll = vPiB[0] * tHat[0] + vPiB[1] * tHat[1];     // = r * omegaActual[idx]
    const vPassive = vPiB[0] * rHat[0] + vPiB[1] * rHat[1];  // Absorbed by 18 passive rollers!
    return {
      index: idx + 1,
      alphaDeg: params.alphasDeg[idx],
      posB,
      vPiB,
      tHat,
      rHat,
      omegaRaw: omegaRaw[idx],
      omegaActual: omegaActual[idx],
      rpmActual: (omegaActual[idx] * 60) / (2 * Math.PI),
      utilizationPct: (Math.abs(omegaActual[idx]) / params.omegaMax) * 100,
      rawUtilizationPct: (Math.abs(omegaRaw[idx]) / params.omegaMax) * 100,
      vRoll,
      vPassive,
    };
  });

  return {
    matrices: mats,
    xiBCmd,
    etaDotCmd,
    omegaRaw,
    xiBReconstructedRaw,
    etaDotReconstructedRaw,
    rawReconstructionErrorL2,
    saturation: sat,
    satUniform,
    satClamp,
    omegaActual,
    xiBActual,
    etaDotActual,
    xiBClamp,
    headingDistortionDeg,
    clampDistortionDeg,
    twistAngleErrorDeg,
    wheelKinematics,
  };
}

/**
 * Exact SE(2) Lie-group exponential map pose integration over dt
 */
export function integratePoseSE2(pose, xiB, dt) {
  const [x, y, psi] = pose;
  const [vx, vy, w] = xiB;
  const dPsi = w * dt;

  let dxB, dyB;
  if (Math.abs(dPsi) < 1e-7) {
    // Second-order Taylor expansion near w -> 0
    const half = 0.5 * dPsi;
    dxB = (vx - vy * half) * dt;
    dyB = (vy + vx * half) * dt;
  } else {
    const sinD = Math.sin(dPsi);
    const oneMinusCosD = 1.0 - Math.cos(dPsi);
    dxB = (vx * sinD - vy * oneMinusCosD) / w;
    dyB = (vx * oneMinusCosD + vy * sinD) / w;
  }

  const c = Math.cos(psi);
  const s = Math.sin(psi);
  const nx = x + c * dxB - s * dyB;
  const ny = y + s * dxB + c * dyB;
  const npsi = wrapAnglePi(psi + dPsi);
  return [nx, ny, npsi];
}

/**
 * Compute exact 2D translational feasible velocity slice (vx_B, vy_B) for a given simultaneous spin omega_B,
 * plus exact 3D Rhombohedron vertices & edges of the feasible twist polytope.
 */
export function computeSimultaneousCapability(params = DEFAULT_CAD_PARAMS, omegaB = 0, nSamples = 360) {
  const { r, L, omegaMax } = params;
  const { J_IK, J_FK } = buildKinematicsMatrices(params);

  const omegaBMax = (r * omegaMax) / L;
  const spinRatio = Math.min(1.5, Math.abs(omegaB) / omegaBMax);
  const omegaRot = (L / r) * omegaB;

  const boundary = [];
  let vIsoMin = Infinity;
  let vPeakMax = 0;

  if (Math.abs(omegaRot) >= omegaMax - 1e-9) {
    vIsoMin = 0;
    vPeakMax = 0;
  } else {
    for (let k = 0; k < nSamples; k++) {
      const beta = (2 * Math.PI * k) / nSamples;
      const cb = Math.cos(beta);
      const sb = Math.sin(beta);

      let vMaxDir = Infinity;
      for (let i = 0; i < 3; i++) {
        // omega_i(V) = omegaRot + V * (J_IK[i][0]*cb + J_IK[i][1]*sb)
        const gain = J_IK[i][0] * cb + J_IK[i][1] * sb;
        if (gain > 1e-12) {
          vMaxDir = Math.min(vMaxDir, (omegaMax - omegaRot) / gain);
        } else if (gain < -1e-12) {
          vMaxDir = Math.min(vMaxDir, (-omegaMax - omegaRot) / gain);
        }
      }
      vMaxDir = Math.max(0, vMaxDir);
      if (vMaxDir < vIsoMin) vIsoMin = vMaxDir;
      if (vMaxDir > vPeakMax) vPeakMax = vMaxDir;
      boundary.push([vMaxDir * cb, vMaxDir * sb, vMaxDir, beta]);
    }
  }

  // Compute trade-off curve across spin |omega_B| in [0, omegaBMax]
  const tradeoffCurve = [];
  const N_CURVE = 60;
  for (let j = 0; j <= N_CURVE; j++) {
    const wTest = (omegaBMax * j) / N_CURVE;
    const wRot = (L / r) * wTest;
    let vMin = Infinity;
    let vMax = 0;
    if (j === N_CURVE) {
      vMin = 0;
      vMax = 0;
    } else {
      for (let k = 0; k < 180; k++) {
        const beta = (2 * Math.PI * k) / 180;
        const cb = Math.cos(beta);
        const sb = Math.sin(beta);
        let vd = Infinity;
        for (let i = 0; i < 3; i++) {
          const g = J_IK[i][0] * cb + J_IK[i][1] * sb;
          if (g > 1e-12) vd = Math.min(vd, (omegaMax - wRot) / g);
          else if (g < -1e-12) vd = Math.min(vd, (-omegaMax - wRot) / g);
        }
        vd = Math.max(0, vd);
        if (vd < vMin) vMin = vd;
        if (vd > vMax) vMax = vd;
      }
    }
    tradeoffCurve.push({
      omegaB: wTest,
      spinPct: (j / N_CURVE) * 100,
      vIso: vMin,
      vPeak: vMax,
    });
  }

  // Exact 8 vertices and 12 edges of the 3D Feasible Twist Rhombohedron: J_FK * [-omegaMax, +omegaMax]^3
  const cubeSigns = [
    [-1, -1, -1], [+1, -1, -1], [-1, +1, -1], [+1, +1, -1],
    [-1, -1, +1], [+1, -1, +1], [-1, +1, +1], [+1, +1, +1],
  ];
  const polytopeVertices = J_FK
    ? cubeSigns.map((sg) => mat3Vec3(J_FK, sg.map((s) => s * omegaMax)))
    : [];
  const polytopeEdges = [
    [0, 1], [2, 3], [4, 5], [6, 7],
    [0, 2], [1, 3], [4, 6], [5, 7],
    [0, 4], [1, 5], [2, 6], [3, 7],
  ];

  return {
    omegaBMax,
    vPureIsoMax: r * omegaMax,
    vPurePeakMax: (2 / Math.sqrt(3)) * r * omegaMax,
    spinRatio,
    vIsoAtOmega: Number.isFinite(vIsoMin) ? vIsoMin : 0,
    vPeakAtOmega: vPeakMax,
    boundary,
    tradeoffCurve,
    polytopeVertices,
    polytopeEdges,
  };
}

/**
 * Automated deterministic + Monte Carlo consistency verification suite
 */
export function runConsistencyVerificationSuite(params = DEFAULT_CAD_PARAMS, numSamples = 500) {
  const mats = buildKinematicsMatrices(params);
  if (!mats.J_FK) {
    return { passed: false, reason: "Singular Jacobian (det = 0)" };
  }

  const prod1 = mat3Mul(mats.J_FK, mats.J_IK);
  const prod2 = mat3Mul(mats.J_IK, mats.J_FK);
  const jIdentityErr = Math.max(frobeniusDiffIdentity(prod1), frobeniusDiffIdentity(prod2));

  let maxRotOrthogonalityErr = 0;
  let maxBodyRoundTripErr = 0;
  let maxEarthRoundTripErr = 0;
  let sumSqErr = 0;

  let maxUniformDirErrDeg = 0;
  let maxClampDirErrDeg = 0;
  let sumClampDirErrDeg = 0;
  let overloadedCount = 0;
  let maxBoundViolation = 0;

  // Deterministic LCG PRNG for reproducible textbook benchmark + random jitter
  let seed = 20261202;
  const rand = () => {
    seed = (seed * 1664525 + 1013904223) >>> 0;
    return seed / 4294967296;
  };

  const sampleRecords = [];

  for (let k = 0; k < numSamples; k++) {
    const psi = (rand() * 2 - 1) * Math.PI;
    const R = getRotationMatrixBodyToEarth(psi);
    const RT = getRotationMatrixEarthToBody(psi);
    const rotErr = frobeniusDiffIdentity(mat3Mul(RT, R));
    if (rotErr > maxRotOrthogonalityErr) maxRotOrthogonalityErr = rotErr;

    // Sample wide velocity commands (both inside and outside saturation polytope)
    const etaDot = [
      (rand() * 2 - 1) * 2.2,
      (rand() * 2 - 1) * 2.2,
      (rand() * 2 - 1) * 8.0,
    ];

    const xiB = mat3Vec3(RT, etaDot);
    const omega = mat3Vec3(mats.J_IK, xiB);
    const xiBRec = mat3Vec3(mats.J_FK, omega);
    const etaDotRec = mat3Vec3(R, xiBRec);

    const errB = Math.hypot(xiBRec[0] - xiB[0], xiBRec[1] - xiB[1], xiBRec[2] - xiB[2]);
    const errE = Math.hypot(etaDotRec[0] - etaDot[0], etaDotRec[1] - etaDot[1], etaDotRec[2] - etaDot[2]);

    if (errB > maxBodyRoundTripErr) maxBodyRoundTripErr = errB;
    if (errE > maxEarthRoundTripErr) maxEarthRoundTripErr = errE;
    sumSqErr += errE * errE;

    // Test saturation behavior
    const uSat = applyWheelSpeedLimit(omega, xiB, "uniform", params);
    const cSat = applyWheelSpeedLimit(omega, xiB, "clamp", params);

    for (let i = 0; i < 3; i++) {
      maxBoundViolation = Math.max(
        maxBoundViolation,
        Math.max(0, Math.abs(uSat.omegaLimited[i]) - params.omegaMax),
        Math.max(0, Math.abs(cSat.omegaLimited[i]) - params.omegaMax)
      );
    }

    if (uSat.isSaturated) {
      overloadedCount++;
      const xiU = mat3Vec3(mats.J_FK, uSat.omegaLimited);
      const xiC = mat3Vec3(mats.J_FK, cSat.omegaLimited);
      const vCmd = Math.hypot(xiB[0], xiB[1]);
      const vU = Math.hypot(xiU[0], xiU[1]);
      const vC = Math.hypot(xiC[0], xiC[1]);
      if (vCmd > 1e-4 && vU > 1e-4 && vC > 1e-4) {
        const dU = rad2deg(Math.acos(Math.max(-1, Math.min(1, (xiB[0] * xiU[0] + xiB[1] * xiU[1]) / (vCmd * vU)))));
        const dC = rad2deg(Math.acos(Math.max(-1, Math.min(1, (xiB[0] * xiC[0] + xiB[1] * xiC[1]) / (vCmd * vC)))));
        if (dU > maxUniformDirErrDeg) maxUniformDirErrDeg = dU;
        if (dC > maxClampDirErrDeg) maxClampDirErrDeg = dC;
        sumClampDirErrDeg += dC;
      }
    }

    if (k < 6) {
      sampleRecords.push({
        id: k + 1,
        psiDeg: rad2deg(psi),
        etaDot,
        xiB,
        omega,
        etaDotRec,
        errE,
        saturated: uSat.isSaturated,
      });
    }
  }

  const rmsEarthErr = Math.sqrt(sumSqErr / numSamples);
  const meanClampDirErrDeg = overloadedCount > 0 ? sumClampDirErrDeg / overloadedCount : 0;

  return {
    passed: jIdentityErr < 1e-12 && maxEarthRoundTripErr < 1e-12 && maxBoundViolation < 1e-12,
    numSamples,
    overloadedCount,
    jIdentityErr,
    maxRotOrthogonalityErr,
    maxBodyRoundTripErr,
    maxEarthRoundTripErr,
    rmsEarthErr,
    maxBoundViolation,
    maxUniformDirErrDeg,
    maxClampDirErrDeg,
    meanClampDirErrDeg,
    sampleRecords,
  };
}
