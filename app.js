"use strict";

const TWO_PI = Math.PI * 2;
const CONTROL_HZ = 1000;
const DEFAULT_POLICY_HZ = 10;
const ERROR_TRACE_HZ = CONTROL_HZ;
const TRACKING_ERROR_LOWPASS_HZ = 7;
const EPSILON = 1e-9;

const COLORS = {
  command: "#ffd166",
  reference: "#00d1ff",
  mass: "#ffffff",
  force: "#8f6bff",
  external: "#ff6b35",
  grid: "rgba(255,255,255,0.08)"
};

const STACKS = {
  C1: "C1 proposed",
  C2: "C2 no inertia / desired velocity",
  C3: "C3 manual damping",
  C4: "C4 integral",
  C5: "C5 clipped error"
};

const DEFAULTS = {
  stack: "C1",
  mass: 1,
  stiffness: 750,
  dampingFactor: 0.7,
  angularStiffness: 45,
  angularDampingFactor: 0.7,
  manualDamping: 20,
  manualAngularDamping: 4,
  integralGain: 0,
  errorClip: 0.0075,
  angularErrorClip: 0.35,
  bandwidth: 30,
  velocityLimit: 0.1,
  accelerationLimit: 1,
  jerkLimit: 10000,
  angularVelocityLimit: 1.8,
  angularAccelerationLimit: 12,
  angularJerkLimit: 180,
  policyFrequency: DEFAULT_POLICY_HZ,
  trajectoryAmplitude: 0.1,
  trajectoryFrequency: 0.18,
  admittanceMass: 5,
  admittanceDamping: 80,
  admittanceStiffness: 0,
  forceGain: 600,
  link1: 0.3,
  link2: 0.27,
  link3: 0.035,
  linkMass1: 3.5,
  linkMass2: 2.5,
  linkMass3: 0.9,
  linkCom3: 0.5,
  linkInertia3: 0.0012,
  maxTaskForce: 45,
  maxTaskForceRate: 600,
  maxTaskTorque: 25,
  maxTaskTorqueRate: 250,
  maxJointTorque: 87,
  maxJointVelocity: 2.62,
  actuatorTau: 0.015,
  jointViscousFriction: 0.1,
  jointCoulombFriction: 0.2,
  breakawayVelocity: 0.05,
  sensorCutoff: 35,
  positionNoiseStd: 0.00005,
  velocityNoiseStd: 0.001
};

const ROBOT_DEFAULTS = {
  link1: DEFAULTS.link1,
  link2: DEFAULTS.link2,
  link3: DEFAULTS.link3,
  linkMass1: DEFAULTS.linkMass1,
  linkMass2: DEFAULTS.linkMass2,
  linkMass3: DEFAULTS.linkMass3,
  linkCom3: DEFAULTS.linkCom3,
  linkInertia3: DEFAULTS.linkInertia3,
  q0: [Math.PI / 4, -Math.PI / 2, -Math.PI / 4],
  lambdaDamping: 1e-4,
  lambdaMin: 0.2,
  lambdaMax: 12,
  lambdaThetaMin: 0.005,
  lambdaThetaMax: 1.5,
  coriolisDerivativeStep: 1e-4,
  coriolisClamp: 140
};

const CONTROL_GROUPS = {
  stack: [
    {
      type: "select",
      key: "stack",
      label: "Controller stack",
      options: STACKS
    }
  ],
  mass: [
    {
      type: "range",
      key: "mass",
      label: "Cartesian inertia scale",
      min: 0.3,
      max: 3,
      step: 0.1,
      unit: "x"
    }
  ],
  stiffness: [
    {
      type: "range",
      key: "stiffness",
      label: "Stiffness K",
      min: 10,
      max: 3000,
      step: 10,
      unit: "N/m"
    },
    {
      type: "range",
      key: "angularStiffness",
      label: "Orientation stiffness K_theta",
      min: 1,
      max: 120,
      step: 1,
      unit: "N m/rad"
    }
  ],
  dampingDesign: [
    {
      type: "range",
      key: "dampingFactor",
      label: "Damping factor zeta",
      min: 0.05,
      max: 2,
      step: 0.05,
      unit: ""
    },
    {
      type: "range",
      key: "angularDampingFactor",
      label: "Orientation damping zeta",
      min: 0.05,
      max: 2,
      step: 0.05,
      unit: ""
    }
  ],
  manualDamping: [
    {
      type: "range",
      key: "manualDamping",
      label: "Manual damping D",
      min: 0,
      max: 250,
      step: 1,
      unit: "N s/m"
    },
    {
      type: "range",
      key: "manualAngularDamping",
      label: "Manual angular damping D_theta",
      min: 0,
      max: 20,
      step: 0.1,
      unit: "N m s/rad"
    }
  ],
  integral: [
    {
      type: "range",
      key: "integralGain",
      label: "Integral gain k_i",
      min: 0,
      max: 400,
      step: 5,
      unit: "N/(m s)"
    }
  ],
  clipping: [
    {
      type: "range",
      key: "errorClip",
      label: "C5 error clip e_lim",
      min: 0.001,
      max: 0.03,
      step: 0.0005,
      unit: "m"
    },
    {
      type: "range",
      key: "angularErrorClip",
      label: "C5 theta error clip",
      min: 0.02,
      max: 1,
      step: 0.01,
      unit: "rad"
    }
  ],
  reference: [
    {
      type: "range",
      key: "bandwidth",
      label: "Reference bandwidth w",
      min: 1,
      max: 60,
      step: 0.5,
      unit: "1/s"
    },
    {
      type: "range",
      key: "velocityLimit",
      label: "Velocity limit",
      min: 0.005,
      max: 0.5,
      step: 0.005,
      unit: "m/s"
    },
    {
      type: "range",
      key: "accelerationLimit",
      label: "Acceleration limit",
      min: 0.05,
      max: 2,
      step: 0.05,
      unit: "m/s^2"
    },
    {
      type: "range",
      key: "jerkLimit",
      label: "Jerk limit",
      min: 100,
      max: 20000,
      step: 100,
      unit: "m/s^3"
    }
  ],
  policy: [
    {
      type: "range",
      key: "policyFrequency",
      label: "Policy frequency",
      min: 1,
      max: 30,
      step: 1,
      unit: "Hz"
    }
  ],
  trajectory: [
    {
      type: "range",
      key: "trajectoryAmplitude",
      label: "Trajectory amplitude (max 15 cm)",
      min: 0.001,
      max: 0.15,
      step: 0.001,
      unit: "m"
    },
    {
      type: "range",
      key: "trajectoryFrequency",
      label: "Trajectory frequency",
      min: 0.03,
      max: 2,
      step: 0.01,
      unit: "Hz"
    }
  ],
  admittance: [
    {
      type: "range",
      key: "admittanceMass",
      label: "Admittance mass M_a",
      min: 0.2,
      max: 20,
      step: 0.1,
      unit: "kg"
    },
    {
      type: "range",
      key: "admittanceDamping",
      label: "Admittance damping D_a",
      min: 0,
      max: 250,
      step: 1,
      unit: "N s/m"
    },
    {
      type: "range",
      key: "admittanceStiffness",
      label: "Admittance stiffness K_a",
      min: 0,
      max: 3000,
      step: 25,
      unit: "N/m"
    },
    {
      type: "range",
      key: "forceGain",
      label: "Cursor force gain",
      min: 50,
      max: 2000,
      step: 25,
      unit: "N/m"
    }
  ],
  plant: [
    {
      type: "range",
      key: "link1",
      label: "Link 1 length",
      min: 0.25,
      max: 0.45,
      step: 0.005,
      unit: "m"
    },
    {
      type: "range",
      key: "link2",
      label: "Link 2 length",
      min: 0.25,
      max: 0.45,
      step: 0.005,
      unit: "m"
    },
    {
      type: "range",
      key: "link3",
      label: "Tool link length",
      min: 0.03,
      max: 0.14,
      step: 0.002,
      unit: "m"
    },
    {
      type: "range",
      key: "linkMass1",
      label: "Link 1 effective mass",
      min: 1,
      max: 8,
      step: 0.1,
      unit: "kg"
    },
    {
      type: "range",
      key: "linkMass2",
      label: "Link 2 effective mass",
      min: 0.5,
      max: 6,
      step: 0.1,
      unit: "kg"
    },
    {
      type: "range",
      key: "linkMass3",
      label: "Tool link effective mass",
      min: 0.1,
      max: 3,
      step: 0.05,
      unit: "kg"
    },
    {
      type: "range",
      key: "linkCom3",
      label: "Tool COM ratio",
      min: 0.1,
      max: 1,
      step: 0.05,
      unit: ""
    },
    {
      type: "range",
      key: "linkInertia3",
      label: "Tool rotational inertia",
      min: 0.0001,
      max: 0.02,
      step: 0.0001,
      unit: "kg m^2"
    },
    {
      type: "range",
      key: "maxTaskForce",
      label: "Task force limit",
      min: 5,
      max: 80,
      step: 1,
      unit: "N"
    },
    {
      type: "range",
      key: "maxTaskForceRate",
      label: "Task force slew limit",
      min: 100,
      max: 2000,
      step: 25,
      unit: "N/s"
    },
    {
      type: "range",
      key: "maxTaskTorque",
      label: "Task torque limit",
      min: 1,
      max: 60,
      step: 1,
      unit: "N m"
    },
    {
      type: "range",
      key: "maxTaskTorqueRate",
      label: "Task torque slew limit",
      min: 25,
      max: 1000,
      step: 25,
      unit: "N m/s"
    },
    {
      type: "range",
      key: "maxJointTorque",
      label: "Joint torque limit",
      min: 12,
      max: 87,
      step: 1,
      unit: "N m"
    },
    {
      type: "range",
      key: "maxJointVelocity",
      label: "Joint velocity limit",
      min: 0.5,
      max: 5.26,
      step: 0.01,
      unit: "rad/s"
    },
    {
      type: "range",
      key: "actuatorTau",
      label: "Actuator time constant",
      min: 0.003,
      max: 0.05,
      step: 0.001,
      unit: "s"
    },
    {
      type: "range",
      key: "jointViscousFriction",
      label: "Joint viscous friction",
      min: 0,
      max: 0.5,
      step: 0.01,
      unit: "N m s/rad"
    },
    {
      type: "range",
      key: "jointCoulombFriction",
      label: "Joint Coulomb friction",
      min: 0,
      max: 1,
      step: 0.01,
      unit: "N m"
    },
    {
      type: "range",
      key: "breakawayVelocity",
      label: "Breakaway velocity",
      min: 0.01,
      max: 0.15,
      step: 0.005,
      unit: "rad/s"
    },
    {
      type: "range",
      key: "sensorCutoff",
      label: "Sensor low-pass",
      min: 10,
      max: 100,
      step: 1,
      unit: "Hz"
    },
    {
      type: "range",
      key: "positionNoiseStd",
      label: "Position noise std.",
      min: 0,
      max: 0.0002,
      step: 0.000005,
      unit: "m"
    },
    {
      type: "range",
      key: "velocityNoiseStd",
      label: "Velocity noise std.",
      min: 0,
      max: 0.01,
      step: 0.0005,
      unit: "m/s"
    }
  ]
};

const RL_REACH_DEFAULTS = {
  episodeLength: 100,
  goalX: 0.4,
  goalY: 0.2,
  successThreshold: 0.01,
  actionScale: 0.01,
  resetRange: 0.05,
  policyHz: DEFAULT_POLICY_HZ,
  batchSize: 256,
  onlineReplayCapacity: 200000,
  demoReplayCapacity: 200000,
  trainingStarts: 100,
  updatesPerStep: 2,
  policyPublishPeriod: 50,
  explorationNoise: 0.22,
  seed: 42,
  discount: 0.97,
  obstacleX: 0.4,
  obstacleY: 0.05,
  obstacleWidth: 0.1,
  obstacleHeight: 0.1,
  obstacleMargin: 0.008
};

const RL_WORKSPACE_METERS = 0.32;
const RL_TWIST_SCALE = 0.5;
const POLICY_FIELD_GRID = 49;
const POLICY_FIELD_REACH_TOLERANCE = 1e-4;
const POLICY_FIELD_DOT_EPSILON = 0.03;
const POLICY_FIELD_MIN_ARROW_PX = 10;
const POLICY_FIELD_MAX_ARROW_PX = 24;
const POLICY_FIELD_ARROW_GRID_RATIO = 0.9;
const POLICY_FIELD_MAX_ACTION_MAGNITUDE = 1;
const POLICY_FIELD_IDLE_EVAL_BATCH = 128;
const POLICY_FIELD_TRAINING_EVAL_BATCH = 16;
const RL_OBSERVATION_DIM = 4;
const RL_ACTION_DIM = 2;

function shouldStoreDemoTransition(mode, transition) {
  return (mode === "demonstration" || mode === "training")
    && Boolean(transition?.intervened);
}

function vec(x = 0, y = 0, theta = 0) {
  return { x, y, theta };
}

function normalizeAngle(angle = 0) {
  return Math.atan2(Math.sin(angle), Math.cos(angle));
}

function add(a, b) {
  return {
    x: a.x + b.x,
    y: a.y + b.y,
    theta: (a.theta ?? 0) + (b.theta ?? 0)
  };
}

function sub(a, b) {
  return {
    x: a.x - b.x,
    y: a.y - b.y,
    theta: (a.theta ?? 0) - (b.theta ?? 0)
  };
}

function poseError(target, current) {
  return {
    x: target.x - current.x,
    y: target.y - current.y,
    theta: normalizeAngle((target.theta ?? 0) - (current.theta ?? 0))
  };
}

function scale(v, s) {
  return { x: v.x * s, y: v.y * s, theta: (v.theta ?? 0) * s };
}

function length(v) {
  return Math.hypot(v.x, v.y);
}

function clamp(value, min, max) {
  return Math.min(max, Math.max(min, value));
}

function clampScalar(value, limit) {
  return clamp(value, -limit, limit);
}

function clampVec(v, limit) {
  return { x: clampScalar(v.x, limit), y: clampScalar(v.y, limit), theta: clampScalar(v.theta ?? 0, limit) };
}

function clampTask(v, linearLimit, angularLimit = linearLimit) {
  return {
    x: clampScalar(v.x, linearLimit),
    y: clampScalar(v.y, linearLimit),
    theta: clampScalar(v.theta ?? 0, angularLimit)
  };
}

function clampVecNorm(v, limit) {
  const magnitude = length(v);
  if (magnitude <= limit || magnitude <= EPSILON) return { ...v, theta: v.theta ?? 0 };
  const ratio = limit / magnitude;
  return { x: v.x * ratio, y: v.y * ratio, theta: v.theta ?? 0 };
}

function dot(a, b) {
  return a.x * b.x + a.y * b.y;
}

function matVec(m, v) {
  const values = [v.x, v.y, v.theta ?? 0];
  const result = m.map((row) => row.reduce((sum, value, index) => sum + value * (values[index] ?? 0), 0));
  return vecFromArray(result);
}

function matMul(a, b) {
  const cols = b[0].length;
  return a.map((row) => (
    Array.from({ length: cols }, (_, col) => row.reduce((sum, value, index) => sum + value * b[index][col], 0))
  ));
}

function matTranspose(m) {
  return m[0].map((_, col) => m.map((row) => row[col]));
}

function matScale(m, scalar) {
  return m.map((row) => row.map((value) => value * scalar));
}

function matAdd(a, b) {
  return a.map((row, rowIndex) => row.map((value, colIndex) => value + b[rowIndex][colIndex]));
}

function matSub(a, b) {
  return a.map((row, rowIndex) => row.map((value, colIndex) => value - b[rowIndex][colIndex]));
}

function matSym(m) {
  return m.map((row, rowIndex) => row.map((value, colIndex) => 0.5 * (value + m[colIndex][rowIndex])));
}

function matIdentity(size = 2) {
  return Array.from({ length: size }, (_, row) => (
    Array.from({ length: size }, (_, col) => row === col ? 1 : 0)
  ));
}

function matVecArray(m, values) {
  return m.map((row) => row.reduce((sum, value, index) => sum + value * (values[index] ?? 0), 0));
}

function jointAdd(a, b) {
  return a.map((value, index) => value + (b[index] ?? 0));
}

function jointSub(a, b) {
  return a.map((value, index) => value - (b[index] ?? 0));
}

function jointScale(values, scalar) {
  return values.map((value) => value * scalar);
}

function jointClamp(values, limit) {
  return values.map((value) => clamp(value, -limit, limit));
}

function jointToVec(values) {
  return vec(values[0], values[1], values[2] ?? 0);
}

function jointNorm(values) {
  return Math.hypot(...values);
}

function matInv2(m, damping = 0) {
  const a = m[0][0] + damping;
  const b = m[0][1];
  const c = m[1][0];
  const d = m[1][1] + damping;
  const det = a * d - b * c;
  if (Math.abs(det) < 1e-9) {
    const regularized = damping > 0 ? damping * 10 : 1e-4;
    return matInv2(m, regularized);
  }
  return [
    [d / det, -b / det],
    [-c / det, a / det]
  ];
}

function matInv3(m, damping = 0) {
  const a = m[0][0] + damping;
  const b = m[0][1];
  const c = m[0][2];
  const d = m[1][0];
  const e = m[1][1] + damping;
  const f = m[1][2];
  const g = m[2][0];
  const h = m[2][1];
  const i = m[2][2] + damping;
  const cofactor00 = e * i - f * h;
  const cofactor01 = -(d * i - f * g);
  const cofactor02 = d * h - e * g;
  const cofactor10 = -(b * i - c * h);
  const cofactor11 = a * i - c * g;
  const cofactor12 = -(a * h - b * g);
  const cofactor20 = b * f - c * e;
  const cofactor21 = -(a * f - c * d);
  const cofactor22 = a * e - b * d;
  const det = a * cofactor00 + b * cofactor01 + c * cofactor02;
  if (Math.abs(det) < 1e-9) {
    const regularized = damping > 0 ? damping * 10 : 1e-4;
    return matInv3(m, regularized);
  }
  const invDet = 1 / det;
  return [
    [cofactor00 * invDet, cofactor10 * invDet, cofactor20 * invDet],
    [cofactor01 * invDet, cofactor11 * invDet, cofactor21 * invDet],
    [cofactor02 * invDet, cofactor12 * invDet, cofactor22 * invDet]
  ];
}

function matInv(m, damping = 0) {
  if (m.length === 2) return matInv2(m, damping);
  if (m.length === 3) return matInv3(m, damping);
  throw new Error(`Unsupported matrix size ${m.length}`);
}

function matClampEigenSym2(m, minValue, maxValue) {
  const a = m[0][0];
  const b = (m[0][1] + m[1][0]) * 0.5;
  const d = m[1][1];
  const trace = a + d;
  const diff = a - d;
  const root = Math.hypot(diff, 2 * b);
  const l1 = clamp((trace + root) * 0.5, minValue, maxValue);
  const l2 = clamp((trace - root) * 0.5, minValue, maxValue);

  if (Math.abs(b) < 1e-12 && Math.abs(diff) < 1e-12) {
    return [
      [l1, 0],
      [0, l1]
    ];
  }

  const angle = 0.5 * Math.atan2(2 * b, diff);
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  return [
    [l1 * c * c + l2 * s * s, (l1 - l2) * c * s],
    [(l1 - l2) * c * s, l1 * s * s + l2 * c * c]
  ];
}

function symEigen2(m) {
  const a = m[0][0];
  const b = 0.5 * (m[0][1] + m[1][0]);
  const d = m[1][1];
  const trace = a + d;
  const diff = a - d;
  const root = Math.hypot(diff, 2 * b);
  if (root < 1e-12) {
    return {
      values: [trace * 0.5, trace * 0.5],
      vectors: matIdentity()
    };
  }
  const angle = 0.5 * Math.atan2(2 * b, diff);
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  return {
    values: [(trace + root) * 0.5, (trace - root) * 0.5],
    vectors: [
      [c, -s],
      [s, c]
    ]
  };
}

function matFromSymEigen(values, vectors) {
  const v = vectors;
  return [
    [
      values[0] * v[0][0] * v[0][0] + values[1] * v[0][1] * v[0][1],
      values[0] * v[0][0] * v[1][0] + values[1] * v[0][1] * v[1][1]
    ],
    [
      values[0] * v[1][0] * v[0][0] + values[1] * v[1][1] * v[0][1],
      values[0] * v[1][0] * v[1][0] + values[1] * v[1][1] * v[1][1]
    ]
  ];
}

function matSqrtSym2(m) {
  const eigen = symEigen2(matSym(m));
  return matFromSymEigen(eigen.values.map((value) => Math.sqrt(Math.max(EPSILON, value))), eigen.vectors);
}

function matInvSqrtSym2(m) {
  const eigen = symEigen2(matSym(m));
  return matFromSymEigen(eigen.values.map((value) => 1 / Math.sqrt(Math.max(EPSILON, value))), eigen.vectors);
}

function modalDampingMatrix(lambda, stiffness, dampingFactor) {
  const kx = matScale(matIdentity(), stiffness);
  const lambdaSqrt = matSqrtSym2(lambda);
  const lambdaInvSqrt = matInvSqrtSym2(lambda);
  const modal = matMul(matMul(lambdaInvSqrt, kx), lambdaInvSqrt);
  const eigen = symEigen2(matSym(modal));
  const modalDamping = matFromSymEigen(
    eigen.values.map((value) => 2 * dampingFactor * Math.sqrt(Math.max(0, value))),
    eigen.vectors
  );
  return matSym(matMul(matMul(lambdaSqrt, modalDamping), lambdaSqrt));
}

function vecFromArray(values) {
  return { x: values[0] ?? 0, y: values[1] ?? 0, theta: values[2] ?? 0 };
}

function taskStiffnessMatrix(params) {
  return [
    [Number(params.stiffness) || DEFAULTS.stiffness, 0, 0],
    [0, Number(params.stiffness) || DEFAULTS.stiffness, 0],
    [0, 0, Number(params.angularStiffness) || DEFAULTS.angularStiffness]
  ];
}

function taskDampingMatrix(lambda, params, manual = false) {
  if (manual) {
    return [
      [Number(params.manualDamping) || 0, 0, 0],
      [0, Number(params.manualDamping) || 0, 0],
      [0, 0, Number(params.manualAngularDamping) || 0]
    ];
  }
  const kx = Math.max(0, Number(params.stiffness) || DEFAULTS.stiffness);
  const kt = Math.max(0, Number(params.angularStiffness) || DEFAULTS.angularStiffness);
  const zeta = Math.max(0, Number(params.dampingFactor) || DEFAULTS.dampingFactor);
  const zetaTheta = Math.max(0, Number(params.angularDampingFactor) || DEFAULTS.angularDampingFactor);
  const translationalDamping = modalDampingMatrix(
    [
      [lambda[0][0], lambda[0][1]],
      [lambda[1][0], lambda[1][1]]
    ],
    kx,
    zeta
  );
  return [
    [translationalDamping[0][0], translationalDamping[0][1], 0],
    [translationalDamping[1][0], translationalDamping[1][1], 0],
    [0, 0, 2 * zetaTheta * Math.sqrt(Math.max(EPSILON, lambda[2][2] * kt))]
  ];
}

function formatNumber(value, digits = 2) {
  if (!Number.isFinite(value)) return "0";
  return value.toFixed(digits);
}

function formatControlValue(value, unit) {
  const numeric = Number(value);
  const absolute = Math.abs(numeric);
  let digits = 2;
  if (absolute > 0 && absolute < 0.0001) digits = 6;
  else if (absolute < 0.001) digits = 5;
  else if (absolute < 0.01) digits = 4;
  else if (absolute < 1) digits = 3;
  else if (absolute >= 100) digits = 0;
  let text = numeric.toFixed(digits);
  if (digits > 0) text = text.replace(/\.?0+$/, "");
  return unit ? `${text} ${unit}` : text;
}

function makeState(overrides = {}) {
  return { ...DEFAULTS, ...overrides };
}

function cloneMotionState(state) {
  return {
    x: { ...state.x },
    v: { ...state.v },
    a: { ...state.a },
    jerk: state.jerk ? { ...state.jerk } : vec()
  };
}

function policyReferenceCommand(targetPose, basePose, policyHz) {
  const rate = Math.max(EPSILON, Number(policyHz) || DEFAULT_POLICY_HZ);
  return {
    x: { ...targetPose },
    v: scale(poseError(targetPose, basePose), rate),
    a: vec(),
    jerk: vec()
  };
}

function tracePoint(point, time) {
  return { x: point.x, y: point.y, t: time };
}

function controlsForStack(stack) {
  switch (stack) {
    case "C2":
      return [...CONTROL_GROUPS.stiffness, ...CONTROL_GROUPS.dampingDesign];
    case "C3":
      return [...CONTROL_GROUPS.stiffness, ...CONTROL_GROUPS.manualDamping];
    case "C4":
      return [...CONTROL_GROUPS.stiffness, ...CONTROL_GROUPS.manualDamping, ...CONTROL_GROUPS.integral];
    case "C5":
      return [...CONTROL_GROUPS.stiffness, ...CONTROL_GROUPS.manualDamping, ...CONTROL_GROUPS.clipping];
    case "C1":
    default:
      return [...CONTROL_GROUPS.mass, ...CONTROL_GROUPS.stiffness, ...CONTROL_GROUPS.dampingDesign];
  }
}

function groupsForDemo(kind, state) {
  const groups = [];

  if (kind === "trajectory") {
    groups.push({ title: "Controller stack", controls: CONTROL_GROUPS.stack });
    groups.push({ title: "Policy command", controls: CONTROL_GROUPS.policy });
    groups.push({ title: "Square trajectory", controls: CONTROL_GROUPS.trajectory });
  }

  if (kind === "guidance") {
    groups.push({ title: "Admittance", controls: CONTROL_GROUPS.admittance });
  }

  if (state.stack === "C1") {
    groups.push({ title: "Reference generator", controls: CONTROL_GROUPS.reference });
  }
  groups.push({ title: "Impedance controller", controls: controlsForStack(state.stack) });
  groups.push({ title: "Robot parameters", controls: CONTROL_GROUPS.plant, collapsible: true, collapsed: true });

  return groups;
}

function buildControls(container, state, groups, onChange, onReset) {
  container.innerHTML = "";
  for (const group of groups) {
    const groupEl = document.createElement(group.collapsible ? "details" : "section");
    groupEl.className = group.collapsible ? "control-group collapsible-control-group" : "control-group";
    if (group.collapsible) {
      groupEl.open = !group.collapsed;
      const summary = document.createElement("summary");
      const title = document.createElement("h3");
      title.textContent = group.title;
      summary.append(title);
      groupEl.append(summary);
    } else {
      const title = document.createElement("h3");
      title.textContent = group.title;
      groupEl.append(title);
    }

    for (const spec of group.controls) {
      const row = document.createElement("label");
      row.className = "control-row";

      const label = document.createElement("span");
      label.className = "control-label";
      const text = document.createElement("span");
      text.textContent = spec.label;
      const value = document.createElement("span");
      value.className = "control-value";
      value.textContent = spec.type === "range" ? formatControlValue(state[spec.key], spec.unit) : STACKS[state[spec.key]];
      label.append(text, value);

      let input;
      if (spec.type === "select") {
        input = document.createElement("select");
        for (const [key, name] of Object.entries(spec.options)) {
          const option = document.createElement("option");
          option.value = key;
          option.textContent = name;
          input.append(option);
        }
        input.value = state[spec.key];
      } else {
        input = document.createElement("input");
        input.type = "range";
        input.min = String(spec.min);
        input.max = String(spec.max);
        input.step = String(spec.step);
        input.value = String(state[spec.key]);
      }

      input.addEventListener("input", () => {
        state[spec.key] = spec.type === "select" ? input.value : Number(input.value);
        value.textContent = spec.type === "range" ? formatControlValue(state[spec.key], spec.unit) : STACKS[state[spec.key]];
        onChange(spec.key);
      });

      row.append(label, input);
      groupEl.append(row);
    }

    container.append(groupEl);
  }

  const reset = document.createElement("button");
  reset.type = "button";
  reset.className = "reset-button";
  reset.textContent = "Reset simulation";
  reset.addEventListener("click", onReset);
  container.append(reset);
}

class SeededNoise {
  constructor(seed = 0x6d2b79f5) {
    this.initialSeed = seed >>> 0;
    this.seed = this.initialSeed;
    this.spare = null;
  }

  reset() {
    this.seed = this.initialSeed;
    this.spare = null;
  }

  uniform() {
    this.seed = (1664525 * this.seed + 1013904223) >>> 0;
    return (this.seed + 1) / 4294967297;
  }

  gaussian() {
    if (this.spare !== null) {
      const value = this.spare;
      this.spare = null;
      return value;
    }
    const u = Math.max(this.uniform(), 1e-12);
    const v = this.uniform();
    const radius = Math.sqrt(-2 * Math.log(u));
    const angle = TWO_PI * v;
    this.spare = radius * Math.sin(angle);
    return radius * Math.cos(angle);
  }
}

class ThreeDofRobotPlant {
  constructor(params = DEFAULTS) {
    this.noise = new SeededNoise();
    this.configure(params);
    this.reset(vec());
  }

  configure(params = DEFAULTS) {
    this.l1 = Math.max(0.05, Number(params.link1) || ROBOT_DEFAULTS.link1);
    this.l2 = Math.max(0.05, Number(params.link2) || ROBOT_DEFAULTS.link2);
    this.l3 = Math.max(0.01, Number(params.link3) || ROBOT_DEFAULTS.link3);
    this.m1 = Math.max(0.05, Number(params.linkMass1) || ROBOT_DEFAULTS.linkMass1);
    this.m2 = Math.max(0.05, Number(params.linkMass2) || ROBOT_DEFAULTS.linkMass2);
    this.m3 = Math.max(0.02, Number(params.linkMass3) || ROBOT_DEFAULTS.linkMass3);
    this.com3 = clamp(Number(params.linkCom3) || ROBOT_DEFAULTS.linkCom3, 0.05, 1);
    this.i3 = Math.max(1e-5, Number(params.linkInertia3) || ROBOT_DEFAULTS.linkInertia3);
    this.homeQ = [...ROBOT_DEFAULTS.q0];
    this.home = this.forwardKinematics(this.homeQ);
    this.minWristReach = Math.abs(this.l1 - this.l2) + 0.012;
    this.maxWristReach = this.l1 + this.l2 - 0.012;
    this.maxReach = this.l1 + this.l2 + this.l3;
  }

  reset(initialLocalTarget = vec()) {
    this.configure(this.paramsForReset || DEFAULTS);
    this.noise.reset();
    this.q = this.jacobianSeededConfiguration(initialLocalTarget);
    this.qd = [0, 0, 0];
    this.qdd = [0, 0, 0];
    this.commandedTorque = [0, 0, 0];
    this.actuatorTorque = [0, 0, 0];
    this.frictionTorque = [0, 0, 0];
    this.previousTrueVelocity = vec();
    this.previousLambda = this.taskInertia();
    const state = this.trueState();
    this.filteredPosition = { ...state.x };
    this.filteredVelocity = { ...state.v };
    this.lastCartesianAcceleration = vec();
  }

  resetWithParams(params, initialLocalTarget = vec()) {
    this.paramsForReset = { ...params };
    this.configure(params);
    this.reset(initialLocalTarget);
  }

  forwardKinematics(q = this.q) {
    const q1 = q[0];
    const q12 = q[0] + q[1];
    const q123 = q12 + q[2];
    return vec(
      this.l1 * Math.cos(q1) + this.l2 * Math.cos(q12) + this.l3 * Math.cos(q123),
      this.l1 * Math.sin(q1) + this.l2 * Math.sin(q12) + this.l3 * Math.sin(q123),
      normalizeAngle(q123)
    );
  }

  jacobian(q = this.q) {
    const q1 = q[0];
    const q12 = q[0] + q[1];
    const q123 = q12 + q[2];
    const s1 = Math.sin(q1);
    const c1 = Math.cos(q1);
    const s12 = Math.sin(q12);
    const c12 = Math.cos(q12);
    const s123 = Math.sin(q123);
    const c123 = Math.cos(q123);
    return [
      [-this.l1 * s1 - this.l2 * s12 - this.l3 * s123, -this.l2 * s12 - this.l3 * s123, -this.l3 * s123],
      [this.l1 * c1 + this.l2 * c12 + this.l3 * c123, this.l2 * c12 + this.l3 * c123, this.l3 * c123],
      [1, 1, 1]
    ];
  }

  jacobianDot(q = this.q, qd = this.qd) {
    const q1 = q[0];
    const q12 = q[0] + q[1];
    const q123 = q12 + q[2];
    const qd1 = qd[0];
    const qd12 = qd[0] + qd[1];
    const qd123 = qd12 + qd[2];
    const s1 = Math.sin(q1);
    const c1 = Math.cos(q1);
    const s12 = Math.sin(q12);
    const c12 = Math.cos(q12);
    const s123 = Math.sin(q123);
    const c123 = Math.cos(q123);
    return [
      [
        -this.l1 * c1 * qd1 - this.l2 * c12 * qd12 - this.l3 * c123 * qd123,
        -this.l2 * c12 * qd12 - this.l3 * c123 * qd123,
        -this.l3 * c123 * qd123
      ],
      [
        -this.l1 * s1 * qd1 - this.l2 * s12 * qd12 - this.l3 * s123 * qd123,
        -this.l2 * s12 * qd12 - this.l3 * s123 * qd123,
        -this.l3 * s123 * qd123
      ],
      [0, 0, 0]
    ];
  }

  linkEndpoints(q = this.q) {
    const q1 = q[0];
    const q12 = q[0] + q[1];
    const q123 = q12 + q[2];
    const base = vec();
    const elbow = vec(this.l1 * Math.cos(q1), this.l1 * Math.sin(q1), q1);
    const wrist = vec(
      elbow.x + this.l2 * Math.cos(q12),
      elbow.y + this.l2 * Math.sin(q12),
      normalizeAngle(q12)
    );
    const tip = vec(
      wrist.x + this.l3 * Math.cos(q123),
      wrist.y + this.l3 * Math.sin(q123),
      normalizeAngle(q123)
    );
    return { base, elbow, wrist, tip };
  }

  comJacobian(linkIndex, q = this.q) {
    const q1 = q[0];
    const q12 = q[0] + q[1];
    const q123 = q12 + q[2];
    const s1 = Math.sin(q1);
    const c1 = Math.cos(q1);
    const s12 = Math.sin(q12);
    const c12 = Math.cos(q12);
    const s123 = Math.sin(q123);
    const c123 = Math.cos(q123);

    if (linkIndex === 0) {
      const r1 = this.l1 * 0.5;
      return [
        [-r1 * s1, 0, 0],
        [r1 * c1, 0, 0]
      ];
    }
    if (linkIndex === 1) {
      const r2 = this.l2 * 0.5;
      return [
        [-this.l1 * s1 - r2 * s12, -r2 * s12, 0],
        [this.l1 * c1 + r2 * c12, r2 * c12, 0]
      ];
    }

    const r3 = this.l3 * this.com3;
    return [
      [-this.l1 * s1 - this.l2 * s12 - r3 * s123, -this.l2 * s12 - r3 * s123, -r3 * s123],
      [this.l1 * c1 + this.l2 * c12 + r3 * c123, this.l2 * c12 + r3 * c123, r3 * c123]
    ];
  }

  linkInertias() {
    return [
      (this.m1 * this.l1 * this.l1) / 12,
      (this.m2 * this.l2 * this.l2) / 12,
      this.i3
    ];
  }

  linkMasses() {
    return [this.m1, this.m2, this.m3];
  }

  angularJacobians() {
    return [
      [1, 0, 0],
      [1, 1, 0],
      [1, 1, 1]
    ];
  }

  massMatrix(q = this.q) {
    const masses = this.linkMasses();
    const inertias = this.linkInertias();
    const angularJacobians = this.angularJacobians();
    const matrix = matScale(matIdentity(3), 0);

    for (let link = 0; link < 3; link += 1) {
      const jv = this.comJacobian(link, q);
      const jw = angularJacobians[link];
      for (let row = 0; row < 3; row += 1) {
        for (let col = 0; col < 3; col += 1) {
          matrix[row][col] += masses[link] * (
            jv[0][row] * jv[0][col] + jv[1][row] * jv[1][col]
          ) + inertias[link] * jw[row] * jw[col];
        }
      }
    }

    return matSym(matrix);
  }

  coriolisVector(q = this.q, qd = this.qd) {
    const h = ROBOT_DEFAULTS.coriolisDerivativeStep;
    const derivatives = q.map((_, axis) => {
      const plus = [...q];
      const minus = [...q];
      plus[axis] += h;
      minus[axis] -= h;
      return matScale(matSub(this.massMatrix(plus), this.massMatrix(minus)), 1 / (2 * h));
    });
    const coriolis = [0, 0, 0];

    for (let i = 0; i < 3; i += 1) {
      let value = 0;
      for (let j = 0; j < 3; j += 1) {
        for (let k = 0; k < 3; k += 1) {
          const christoffel = 0.5 * (
            derivatives[k][i][j] + derivatives[j][i][k] - derivatives[i][j][k]
          );
          value += christoffel * qd[j] * qd[k];
        }
      }
      coriolis[i] = clamp(value, -ROBOT_DEFAULTS.coriolisClamp, ROBOT_DEFAULTS.coriolisClamp);
    }

    return coriolis;
  }

  gravityVector() {
    return [0, 0, 0];
  }

  clampTaskInertia(lambda) {
    const diagonal = [
      clamp(lambda[0][0], ROBOT_DEFAULTS.lambdaMin, ROBOT_DEFAULTS.lambdaMax),
      clamp(lambda[1][1], ROBOT_DEFAULTS.lambdaMin, ROBOT_DEFAULTS.lambdaMax),
      clamp(lambda[2][2], ROBOT_DEFAULTS.lambdaThetaMin, ROBOT_DEFAULTS.lambdaThetaMax)
    ];
    const result = matScale(matIdentity(3), 0);
    for (let row = 0; row < 3; row += 1) {
      result[row][row] = diagonal[row];
    }
    for (let row = 0; row < 3; row += 1) {
      for (let col = row + 1; col < 3; col += 1) {
        const limit = 0.45 * Math.sqrt(diagonal[row] * diagonal[col]);
        const value = clamp(lambda[row][col], -limit, limit);
        result[row][col] = value;
        result[col][row] = value;
      }
    }
    return result;
  }

  taskInertia(q = this.q) {
    const jacobian = this.jacobian(q);
    const invMassMatrix = matInv3(this.massMatrix(q), 1e-9);
    const operational = matMul(matMul(jacobian, invMassMatrix), matTranspose(jacobian));
    const lambda = matSym(matInv3(operational, ROBOT_DEFAULTS.lambdaDamping));
    return this.clampTaskInertia(lambda);
  }

  dynamicsSnapshot(dt) {
    const q = [...this.q];
    const qdot = [...this.qd];
    const massMatrix = this.massMatrix(q);
    const invMassMatrix = matInv3(massMatrix, 1e-9);
    const jacobian = this.jacobian(q);
    const jacobianDot = this.jacobianDot(q, qdot);
    const lambda = this.taskInertia(q);
    const rawLambdaDot = this.previousLambda && dt > EPSILON
      ? matScale(matSub(lambda, this.previousLambda), 1 / dt)
      : matScale(matIdentity(3), 0);
    const lambdaDot = rawLambdaDot.map((row) => row.map((value) => clamp(value, -120, 120)));
    this.previousLambda = lambda.map((row) => [...row]);

    const operational = matMul(matMul(jacobian, invMassMatrix), matTranspose(jacobian));
    const operationalInv = matInv3(operational, ROBOT_DEFAULTS.lambdaDamping);
    const nullspaceProjector = matSub(
      matIdentity(3),
      matMul(matMul(matMul(invMassMatrix, matTranspose(jacobian)), operationalInv), jacobian)
    );

    return {
      q,
      qdot,
      massMatrix,
      invMassMatrix,
      coriolis: this.coriolisVector(q, qdot),
      gravity: this.gravityVector(q),
      jacobian,
      jacobianDot,
      jdotQdot: vecFromArray(matVecArray(jacobianDot, qdot)),
      lambda,
      lambdaDot,
      nullspaceProjector
    };
  }

  trueState() {
    const absolute = this.forwardKinematics();
    const velocity = vecFromArray(matVecArray(this.jacobian(), this.qd));
    return {
      x: poseError(absolute, this.home),
      v: velocity,
      a: this.lastCartesianAcceleration ? { ...this.lastCartesianAcceleration } : vec()
    };
  }

  measuredState() {
    return {
      x: { ...this.filteredPosition },
      v: { ...this.filteredVelocity },
      a: this.lastCartesianAcceleration ? { ...this.lastCartesianAcceleration } : vec()
    };
  }

  absolutePoseFromLocal(localTarget) {
    return vec(
      this.home.x + localTarget.x,
      this.home.y + localTarget.y,
      normalizeAngle(this.home.theta + (localTarget.theta ?? 0))
    );
  }

  clampLocalTarget(localTarget) {
    return poseError(this.clampAbsolutePose(this.absolutePoseFromLocal(localTarget)), this.home);
  }

  clampLocalPositionTarget(localTarget) {
    return this.clampLocalTarget(localTarget);
  }

  isPositionReachable(localTarget, tolerance = 0) {
    const target = this.absolutePoseFromLocal(localTarget);
    const radius = length(target);
    const longestLink = Math.max(this.l1, this.l2, this.l3);
    const innerReach = Math.max(0, longestLink - (this.maxReach - longestLink));
    return radius >= innerReach - tolerance && radius <= this.maxReach + tolerance;
  }

  clampAbsolutePose(target) {
    const radius = length(target);
    const longestLink = Math.max(this.l1, this.l2, this.l3);
    const innerReach = Math.max(0, longestLink - (this.maxReach - longestLink));
    const boundedRadius = radius < EPSILON
      ? innerReach
      : clamp(radius, innerReach, this.maxReach);
    const ratio = radius < EPSILON ? 1 : boundedRadius / radius;
    return radius < EPSILON
      ? vec(innerReach, 0, normalizeAngle(target.theta ?? this.home.theta))
      : vec(target.x * ratio, target.y * ratio, normalizeAngle(target.theta ?? this.home.theta));
  }

  jacobianSeededConfiguration(localTarget) {
    const target = this.clampAbsolutePose(this.absolutePoseFromLocal(localTarget));
    const q = [...this.homeQ];
    const damping = 1e-4;
    const maxStep = 0.08;

    for (let iteration = 0; iteration < 32; iteration += 1) {
      const current = this.forwardKinematics(q);
      const error = poseError(target, current);
      if (length(error) < 1e-5 && Math.abs(error.theta ?? 0) < 1e-4) break;

      const taskStep = [
        clamp(error.x, -0.04, 0.04),
        clamp(error.y, -0.04, 0.04),
        clamp(error.theta ?? 0, -0.08, 0.08)
      ];
      const jacobian = this.jacobian(q);
      const jacobianTranspose = matTranspose(jacobian);
      const dampedOperational = matAdd(
        matMul(jacobian, jacobianTranspose),
        matScale(matIdentity(3), damping)
      );
      const delta = matVecArray(matMul(jacobianTranspose, matInv3(dampedOperational)), taskStep);

      for (let index = 0; index < q.length; index += 1) {
        q[index] = normalizeAngle(q[index] + clamp(delta[index] ?? 0, -maxStep, maxStep));
      }
    }

    return q;
  }

  updateSensor(params, dt) {
    const trueState = this.trueState();
    const cutoff = Math.max(0.1, Number(params.sensorCutoff) || DEFAULTS.sensorCutoff);
    const alpha = 1 - Math.exp(-TWO_PI * cutoff * dt);
    const positionNoiseStd = Math.max(0, Number(params.positionNoiseStd ?? DEFAULTS.positionNoiseStd));
    const velocityNoiseStd = Math.max(0, Number(params.velocityNoiseStd ?? DEFAULTS.velocityNoiseStd));
    const angularPositionNoiseStd = positionNoiseStd / Math.max(0.02, this.l3);
    const angularVelocityNoiseStd = velocityNoiseStd / Math.max(0.02, this.l3);
    const noisyPosition = add(trueState.x, vec(
      this.noise.gaussian() * positionNoiseStd,
      this.noise.gaussian() * positionNoiseStd,
      this.noise.gaussian() * angularPositionNoiseStd
    ));
    const noisyVelocity = add(trueState.v, vec(
      this.noise.gaussian() * velocityNoiseStd,
      this.noise.gaussian() * velocityNoiseStd,
      this.noise.gaussian() * angularVelocityNoiseStd
    ));
    const positionDelta = poseError(noisyPosition, this.filteredPosition);
    this.filteredPosition = add(this.filteredPosition, scale(positionDelta, alpha));
    this.filteredPosition.theta = normalizeAngle(this.filteredPosition.theta);
    this.filteredVelocity = add(this.filteredVelocity, scale(sub(noisyVelocity, this.filteredVelocity), alpha));
  }

  step(commandedTorque, params, dt) {
    this.configure(params);
    const maxTorque = Math.max(0.1, Number(params.maxJointTorque) || DEFAULTS.maxJointTorque);
    const maxVelocity = Math.max(0.1, Number(params.maxJointVelocity) || DEFAULTS.maxJointVelocity);
    const actuatorTau = Math.max(0.0005, Number(params.actuatorTau) || DEFAULTS.actuatorTau);

    this.commandedTorque = jointClamp(commandedTorque, maxTorque);
    const actuatorAlpha = 1 - Math.exp(-dt / actuatorTau);
    this.actuatorTorque = this.actuatorTorque.map((tau, index) => (
      clamp(tau + actuatorAlpha * (this.commandedTorque[index] - tau), -maxTorque, maxTorque)
    ));

    const viscous = Math.max(0, Number(params.jointViscousFriction) || 0);
    const coulomb = Math.max(0, Number(params.jointCoulombFriction) || 0);
    const breakaway = Math.max(0.001, Number(params.breakawayVelocity) || DEFAULTS.breakawayVelocity);
    this.frictionTorque = this.qd.map((velocity) => (
      viscous * velocity + coulomb * Math.tanh(velocity / breakaway)
    ));

    const invM = matInv3(this.massMatrix(), 1e-9);
    const coriolis = this.coriolisVector();
    const gravity = this.gravityVector();
    const rhs = this.actuatorTorque.map((tau, index) => (
      tau - coriolis[index] - gravity[index] - this.frictionTorque[index]
    ));
    this.qdd = matVecArray(invM, rhs);
    this.qd = this.qd.map((velocity, index) => (
      clamp(velocity + this.qdd[index] * dt, -maxVelocity, maxVelocity)
    ));
    this.q = this.q.map((position, index) => normalizeAngle(position + this.qd[index] * dt));

    const trueState = this.trueState();
    this.lastCartesianAcceleration = scale(sub(trueState.v, this.previousTrueVelocity), 1 / dt);
    this.previousTrueVelocity = { ...trueState.v };
    this.updateSensor(params, dt);

    return {
      trueState: this.trueState(),
      measuredState: this.measuredState(),
      commandedTorque: [...this.commandedTorque],
      actuatorTorque: [...this.actuatorTorque],
      frictionTorque: [...this.frictionTorque]
    };
  }
}

class ReferenceGenerator {
  constructor(initial = vec()) {
    this.x = { ...initial };
    this.v = vec();
    this.a = vec();
    this.jerk = vec();
  }

  reset(initial = vec()) {
    this.x = { ...initial };
    this.v = vec();
    this.a = vec();
    this.jerk = vec();
  }

  step(target, params, dt) {
    const w = params.bandwidth;
    const e = poseError(target.x, this.x);
    const ev = sub(target.v, this.v);
    const ea = sub(target.a, this.a);
    const jerk = add(add(scale(e, w ** 3), scale(ev, 3 * w ** 2)), scale(ea, 3 * w));
    const clippedJerk = clampTask(jerk, params.jerkLimit, params.angularJerkLimit);

    this.jerk = clippedJerk;
    this.a = clampTask(add(this.a, scale(clippedJerk, dt)), params.accelerationLimit, params.angularAccelerationLimit);
    this.v = clampTask(add(this.v, scale(this.a, dt)), params.velocityLimit, params.angularVelocityLimit);
    this.x = add(this.x, scale(this.v, dt));
    this.x.theta = normalizeAngle(this.x.theta);

    return { x: { ...this.x }, v: { ...this.v }, a: { ...this.a }, jerk: clippedJerk };
  }
}

class CartesianImpedanceController {
  constructor() {
    this.integral = vec();
    this.limitedWrench = vec();
  }

  reset() {
    this.integral = vec();
    this.limitedWrench = vec();
  }

  limitWrench(rawWrench, params, dt) {
    const maxForce = Math.max(0.1, Number(params.maxTaskForce) || DEFAULTS.maxTaskForce);
    const maxForceRate = Math.max(1, Number(params.maxTaskForceRate) || DEFAULTS.maxTaskForceRate);
    const maxTorque = Math.max(0.1, Number(params.maxTaskTorque) || DEFAULTS.maxTaskTorque);
    const maxTorqueRate = Math.max(1, Number(params.maxTaskTorqueRate) || DEFAULTS.maxTaskTorqueRate);
    const force = clampVecNorm(rawWrench, maxForce);
    const target = vec(force.x, force.y, clampScalar(rawWrench.theta ?? 0, maxTorque));
    const deltaRaw = sub(target, this.limitedWrench);
    const deltaForce = clampVecNorm(deltaRaw, maxForceRate * dt);
    const deltaTorque = clampScalar(deltaRaw.theta ?? 0, maxTorqueRate * dt);
    const limitedForce = clampVecNorm(add(this.limitedWrench, vec(deltaForce.x, deltaForce.y)), maxForce);
    this.limitedWrench = vec(
      limitedForce.x,
      limitedForce.y,
      clampScalar((this.limitedWrench.theta ?? 0) + deltaTorque, maxTorque)
    );
    return { ...this.limitedWrench };
  }

  nullspaceTorque(params, dynamics) {
    const stiffness = Number(params.nullspaceStiffness) || 0;
    const damping = Number(params.nullspaceDamping) || 0;
    if (Math.abs(stiffness) < EPSILON && Math.abs(damping) < EPSILON) return dynamics.q.map(() => 0);
    const postureError = dynamics.q.map((position, index) => normalizeAngle((ROBOT_DEFAULTS.q0[index] ?? 0) - position));
    const velocityError = jointScale(dynamics.qdot, -1);
    const postureTorque = jointAdd(jointScale(postureError, stiffness), jointScale(velocityError, damping));
    return matVecArray(dynamics.nullspaceProjector, postureTorque);
  }

  compute(params, massState, ref, dynamics, dt) {
    const positionError = poseError(ref.x, massState.x);
    const velocityError = sub(ref.v, massState.v);
    const inertiaScale = params.stack === "C1" ? Math.max(0.05, Number(params.mass) || 1) : 1;
    const lambda = matScale(dynamics.lambda, inertiaScale);
    const lambdaDot = matScale(dynamics.lambdaDot, inertiaScale);
    const stiffnessMatrix = taskStiffnessMatrix(params);
    const designedDamping = taskDampingMatrix(lambda, params);
    const manualDamping = taskDampingMatrix(lambda, params, true);

    if (params.stack === "C4") {
      this.integral = add(this.integral, scale(positionError, dt));
      this.integral = clampTask(this.integral, 1.5, 1.5);
    } else {
      this.integral = vec();
    }

    let rawWrench;
    switch (params.stack) {
      case "C2":
        rawWrench = add(matVec(designedDamping, scale(massState.v, -1)), matVec(stiffnessMatrix, positionError));
        break;
      case "C3":
        rawWrench = add(matVec(manualDamping, scale(massState.v, -1)), matVec(stiffnessMatrix, positionError));
        break;
      case "C4":
        rawWrench = add(
          add(matVec(manualDamping, scale(massState.v, -1)), matVec(stiffnessMatrix, positionError)),
          scale(this.integral, params.integralGain)
        );
        break;
      case "C5":
        rawWrench = add(
          matVec(manualDamping, scale(massState.v, -1)),
          matVec(stiffnessMatrix, clampTask(positionError, params.errorClip, params.angularErrorClip))
        );
        break;
      case "C1":
      default:
        rawWrench = add(
          add(
            add(matVec(lambda, ref.a), matVec(designedDamping, velocityError)),
            matVec(stiffnessMatrix, positionError)
          ),
          add(
            scale(matVec(lambda, dynamics.jdotQdot), -1),
            scale(matVec(lambdaDot, velocityError), 0.5)
          )
        );
        break;
    }

    const wrench = this.limitWrench(rawWrench, params, dt);
    const tauImpRaw = matVecArray(matTranspose(dynamics.jacobian), [rawWrench.x, rawWrench.y, rawWrench.theta ?? 0]);
    const tauImp = matVecArray(matTranspose(dynamics.jacobian), [wrench.x, wrench.y, wrench.theta ?? 0]);
    const tauNull = this.nullspaceTorque(params, dynamics);
    const tauCompensation = jointAdd(dynamics.coriolis, dynamics.gravity);
    const tauCommand = jointAdd(jointAdd(tauImp, tauNull), tauCompensation);
    const tauCommandRaw = jointAdd(jointAdd(tauImpRaw, tauNull), tauCompensation);

    return {
      rawWrench,
      wrench,
      tauImpRaw,
      tauImp,
      tauNull,
      tauCommandRaw,
      tauCommand,
      error: positionError,
      dampingMatrix: params.stack === "C1" || params.stack === "C2" ? designedDamping : manualDamping
    };
  }
}

class AdmittanceController {
  constructor(initial = vec()) {
    this.equilibrium = { ...initial };
    this.x = { ...initial };
    this.v = vec();
    this.a = vec();
  }

  reset(initial = vec()) {
    this.equilibrium = { ...initial };
    this.x = { ...initial };
    this.v = vec();
    this.a = vec();
  }

  step(params, actual, externalForce, dt) {
    const mass = Math.max(0.001, Number(params.admittanceMass) || DEFAULTS.admittanceMass);
    const damping = Math.max(0, Number(params.admittanceDamping) || 0);
    const stiffness = Math.max(0, Number(params.admittanceStiffness) || 0);
    const actualPose = actual?.x || this.equilibrium;
    const springError = poseError(this.x, actualPose);
    const rhs = sub(sub(externalForce, scale(this.v, damping)), scale(springError, stiffness));
    this.a = clampTask(scale(rhs, 1 / mass), params.accelerationLimit, params.angularAccelerationLimit);
    this.v = clampTask(add(this.v, scale(this.a, dt)), params.velocityLimit, params.angularVelocityLimit);
    this.x = add(this.x, scale(this.v, dt));
    this.x.theta = normalizeAngle(this.x.theta);
    return { x: { ...this.x }, v: { ...this.v }, a: { ...this.a } };
  }
}

class Simulation {
  constructor(kind, canvas, readout, state, errorCanvas = null) {
    this.kind = kind;
    this.canvas = canvas;
    this.ctx = canvas.getContext("2d");
    this.errorCanvas = errorCanvas;
    this.errorCtx = errorCanvas ? errorCanvas.getContext("2d") : null;
    this.readout = readout;
    this.params = state;
    this.ref = new ReferenceGenerator();
    this.impedance = new CartesianImpedanceController();
    this.admittance = new AdmittanceController();
    this.plant = new ThreeDofRobotPlant(state);
    this.mass = { x: vec(), v: vec(), a: vec() };
    this.measuredMass = { x: vec(), v: vec(), a: vec() };
    this.time = 0;
    this.accumulator = 0;
    this.lastTimestamp = 0;
    this.lastPolicyUpdate = -Infinity;
    this.nextPolicyUpdate = Infinity;
    this.policySampleTime = 0;
    this.previousPolicyTarget = { x: vec(), v: vec(), a: vec() };
    this.policyTarget = { x: vec(), v: vec(), a: vec() };
    this.controllerTarget = { x: vec(), v: vec(), a: vec(), jerk: vec() };
    this.pointer = { active: false, inside: false, x: 0, y: 0 };
    this.trace = [];
    this.desiredTrace = [];
    this.refTrace = [];
    this.errorTrace = [];
    this.lastErrorTraceTime = -Infinity;
    this.force = vec();
    this.frictionForce = vec();
    this.netForce = vec();
    this.torque = [0, 0, 0];
    this.appliedTorque = [0, 0, 0];
    this.externalForce = vec();
    this.jerk = vec();
    this.setupPointer();
    this.reset();
  }

  setupPointer() {
    this.canvas.addEventListener("pointerdown", (event) => {
      this.canvas.setPointerCapture(event.pointerId);
      this.pointer.active = true;
      this.pointer.inside = true;
      this.updatePointer(event);
    });
    this.canvas.addEventListener("pointermove", (event) => {
      this.pointer.inside = true;
      this.updatePointer(event);
    });
    this.canvas.addEventListener("pointerup", (event) => {
      this.pointer.active = false;
      this.updatePointer(event);
    });
    this.canvas.addEventListener("pointerleave", () => {
      this.pointer.inside = false;
      this.pointer.active = false;
    });
  }

  updatePointer(event) {
    const rect = this.canvas.getBoundingClientRect();
    const px = event.clientX - rect.left;
    const py = event.clientY - rect.top;
    const world = this.kind === "guidance"
      ? this.screenToRobotLocal(px, py, rect.width, rect.height)
      : this.screenToWorld(px, py);
    this.pointer.x = world.x;
    this.pointer.y = world.y;
  }

  reset() {
    this.time = 0;
    this.accumulator = 0;
    this.lastPolicyUpdate = this.kind === "trajectory" ? 0 : -Infinity;
    this.nextPolicyUpdate = this.kind === "trajectory" ? this.policyPeriod() : Infinity;
    this.policySampleTime = 0;
    const initialMassPosition = this.kind === "trajectory" ? this.desiredAt(0).x : vec();
    this.plant.resetWithParams(this.params, initialMassPosition);
    this.mass = this.plant.trueState();
    this.measuredMass = this.plant.measuredState();
    const initialPolicyTarget = this.kind === "trajectory"
      ? this.policyCommandAt(0)
      : { x: vec(), v: vec(), a: vec(), jerk: vec() };
    this.previousPolicyTarget = cloneMotionState(initialPolicyTarget);
    this.policyTarget = cloneMotionState(initialPolicyTarget);
    this.ref.reset(this.mass.x);
    this.admittance.reset(this.mass.x);
    this.impedance.reset();
    this.controllerTarget = cloneMotionState({
      x: { ...this.ref.x },
      v: { ...this.ref.v },
      a: { ...this.ref.a },
      jerk: { ...this.ref.jerk }
    });
    this.trace = [];
    this.desiredTrace = [];
    this.refTrace = [];
    this.errorTrace = [];
    this.lastErrorTraceTime = -Infinity;
    this.force = vec();
    this.frictionForce = vec();
    this.netForce = vec();
    this.torque = [0, 0, 0];
    this.appliedTorque = [0, 0, 0];
    this.externalForce = vec();
    this.jerk = vec();
  }

  usesReferenceGenerator() {
    return this.params.stack === "C1";
  }

  policyFrequency() {
    return clamp(Number(this.params.policyFrequency) || DEFAULT_POLICY_HZ, 1, 30);
  }

  policyPeriod() {
    return 1 / this.policyFrequency();
  }

  trajectoryPeriod() {
    const trajectoryFrequency = Math.max(0.001, Number(this.params.trajectoryFrequency) || DEFAULTS.trajectoryFrequency);
    return 1 / trajectoryFrequency;
  }

  traceWindowSeconds() {
    if (this.kind !== "trajectory") return 2.5;
    return this.trajectoryPeriod();
  }

  pruneTrace(trace) {
    const cutoff = this.time - this.traceWindowSeconds();
    while (trace.length > 2 && trace[1].t < cutoff) trace.shift();
  }

  pushTracePoint(trace, point, time, maxPoints = 400) {
    trace.push(tracePoint(point, time));
    while (trace.length > maxPoints) trace.shift();
    this.pruneTrace(trace);
  }

  pushErrorTrace() {
    if (this.kind !== "trajectory") return;
    const interval = 1 / ERROR_TRACE_HZ;
    if (this.errorTrace.length > 0 && this.time - this.lastErrorTraceTime < interval - EPSILON) {
      this.pruneTrace(this.errorTrace);
      return;
    }
    const error = poseError(this.mass.x, this.policyTarget.x);
    const maxPoints = Math.ceil(this.traceWindowSeconds() * ERROR_TRACE_HZ) + 2;
    this.errorTrace.push({ t: this.time, x: error.x, y: error.y });
    this.lastErrorTraceTime = this.time;
    while (this.errorTrace.length > maxPoints) this.errorTrace.shift();
    this.pruneTrace(this.errorTrace);
  }

  lowPassSeries(points, key, cutoffHz) {
    if (points.length === 0) return [];
    const filtered = [{ t: points[0].t, value: points[0][key] }];
    let value = points[0][key];
    for (let i = 1; i < points.length; i += 1) {
      const dt = Math.max(0, points[i].t - points[i - 1].t);
      const alpha = 1 - Math.exp(-TWO_PI * cutoffHz * dt);
      value += alpha * (points[i][key] - value);
      filtered.push({ t: points[i].t, value });
    }
    return filtered;
  }

  resize() {
    const dpr = Math.max(1, Math.min(window.devicePixelRatio || 1, 2));
    for (const canvas of [this.canvas, this.errorCanvas]) {
      if (!canvas) continue;
      const rect = canvas.getBoundingClientRect();
      const width = Math.max(320, Math.floor(rect.width * dpr));
      const height = Math.max(260, Math.floor(rect.height * dpr));
      if (canvas.width !== width || canvas.height !== height) {
        canvas.width = width;
        canvas.height = height;
      }
    }
  }

  worldSpanY() {
    if (this.kind === "trajectory") {
      return Math.max(0.06, this.params.trajectoryAmplitude * 4.8);
    }
    return 0.32;
  }

  gridStep() {
    const raw = this.worldSpanY() / 6;
    const exponent = Math.floor(Math.log10(raw));
    const scaled = raw / 10 ** exponent;
    const nice = scaled <= 1 ? 1 : scaled <= 2 ? 2 : scaled <= 5 ? 5 : 10;
    return nice * 10 ** exponent;
  }

  screenToWorld(px, py) {
    const rect = this.canvas.getBoundingClientRect();
    const aspect = rect.width / Math.max(1, rect.height);
    const spanY = this.worldSpanY();
    const spanX = spanY * aspect;
    return {
      x: (px / rect.width - 0.5) * spanX,
      y: (0.5 - py / rect.height) * spanY
    };
  }

  worldToScreen(v) {
    const width = this.canvas.width;
    const height = this.canvas.height;
    const aspect = width / Math.max(1, height);
    const spanY = this.worldSpanY();
    const spanX = spanY * aspect;
    return {
      x: width * (0.5 + v.x / spanX),
      y: height * (0.5 - v.y / spanY)
    };
  }

  robotViewLayout(width = this.canvas.width, height = this.canvas.height) {
    const reach = Math.max(EPSILON, this.plant.l1 + this.plant.l2 + this.plant.l3);
    if (this.kind === "trajectory") {
      const baseMargin = Math.max(18, Math.min(width, height) * 0.025);
      const scalePx = Math.max(1, (width - baseMargin) / reach);
      return {
        base: {
          x: baseMargin,
          y: height * 0.5 + this.plant.home.y * scalePx
        },
        reach,
        scalePx
      };
    }
    const radius = Math.max(1, Math.min(width, height) * 0.5);
    return {
      base: {
        x: width * 0.5,
        y: height * 0.5
      },
      reach,
      scalePx: radius / reach
    };
  }

  robotAbsoluteToScreen(position, layout = this.robotViewLayout()) {
    return {
      x: layout.base.x + position.x * layout.scalePx,
      y: layout.base.y - position.y * layout.scalePx
    };
  }

  robotLocalToScreen(position, layout = this.robotViewLayout()) {
    return this.robotAbsoluteToScreen(add(this.plant.home, position), layout);
  }

  screenToRobotLocal(px, py, width, height) {
    const layout = this.robotViewLayout(width, height);
    const absolute = vec(
      (px - layout.base.x) / layout.scalePx,
      (layout.base.y - py) / layout.scalePx,
      normalizeAngle(this.plant.home.theta + (this.mass.x.theta ?? 0))
    );
    return poseError(absolute, this.plant.home);
  }

  desiredAt(t) {
    const a = this.params.trajectoryAmplitude;
    const f = this.params.trajectoryFrequency;
    const phase = ((t * f) % 1 + 1) % 1;
    const side = phase * 4;
    const speed = 8 * a * f;

    if (side < 1) {
      return {
        x: vec(a - 2 * a * side, a, 0),
        v: vec(-speed, 0),
        a: vec()
      };
    }
    if (side < 2) {
      return {
        x: vec(-a, a - 2 * a * (side - 1), 0),
        v: vec(0, -speed),
        a: vec()
      };
    }
    if (side < 3) {
      return {
        x: vec(-a + 2 * a * (side - 2), -a, 0),
        v: vec(speed, 0),
        a: vec()
      };
    }
    return {
      x: vec(a, -a + 2 * a * (side - 3), 0),
      v: vec(0, speed),
      a: vec()
    };
  }

  policyCommandAt(sampleTime) {
    const desired = this.desiredAt(sampleTime);
    const targetPosition = this.plant.clampLocalTarget(desired.x);
    const previous = sampleTime <= EPSILON ? targetPosition : (this.policyTarget?.x || desired.x);
    return policyReferenceCommand(targetPosition, previous, this.policyFrequency());
  }

  updatePolicyTarget() {
    if (this.kind !== "trajectory") return;
    let updated = false;
    while (this.time + EPSILON >= this.nextPolicyUpdate) {
      const sampleTime = this.nextPolicyUpdate;
      const command = this.policyCommandAt(sampleTime);
      this.previousPolicyTarget = cloneMotionState(this.policyTarget);
      this.policyTarget = cloneMotionState(command);
      this.policySampleTime = sampleTime;
      this.lastPolicyUpdate = sampleTime;
      this.nextPolicyUpdate += this.policyPeriod();
      updated = true;
    }
    return updated;
  }

  step(dt) {
    this.time += dt;

    let target;
    let policyUpdated = false;
    if (this.kind === "trajectory") {
      policyUpdated = this.updatePolicyTarget();
      target = this.policyTarget;
      this.externalForce = vec();
    } else {
      const cursor = vec(this.pointer.x, this.pointer.y, 0);
      const endEffectorToCursor = sub(cursor, this.mass.x);
      this.externalForce = this.pointer.active
        ? vec(endEffectorToCursor.x * this.params.forceGain, endEffectorToCursor.y * this.params.forceGain, 0)
        : vec();
      target = this.admittance.step(this.params, this.measuredMass, this.externalForce, dt);
      const constrainedTarget = this.plant.clampLocalTarget(target.x);
      if (length(sub(constrainedTarget, target.x)) > 1e-6) {
        this.admittance.x = { ...constrainedTarget };
        this.admittance.v = vec();
        this.admittance.a = vec();
        target = { x: constrainedTarget, v: vec(), a: vec() };
      }
    }
    target = {
      x: this.plant.clampLocalTarget(target.x),
      v: { ...target.v },
      a: { ...target.a },
      jerk: target.jerk ? { ...target.jerk } : vec()
    };

    let ref;
    if (this.usesReferenceGenerator()) {
      ref = this.ref.step(target, this.params, dt);
      ref.x = this.plant.clampLocalTarget(ref.x);
      this.ref.x = { ...ref.x };
      this.jerk = this.ref.jerk || vec();
    } else {
      this.ref.x = { ...target.x };
      this.ref.v = { ...target.v };
      this.ref.a = { ...target.a };
      this.ref.jerk = vec();
      ref = { x: { ...target.x }, v: { ...target.v }, a: { ...target.a }, jerk: vec() };
      this.jerk = vec();
    }
    this.controllerTarget = cloneMotionState(ref);

    this.measuredMass = this.plant.measuredState();
    const dynamics = this.plant.dynamicsSnapshot(dt);
    const control = this.impedance.compute(
      this.params,
      this.measuredMass,
      ref,
      dynamics,
      dt
    );
    this.force = control.rawWrench;
    this.netForce = control.wrench;
    this.torque = [...control.tauCommand];
    const plantStep = this.plant.step(control.tauCommand, this.params, dt);
    this.mass = plantStep.trueState;
    this.measuredMass = plantStep.measuredState;
    this.appliedTorque = [...plantStep.actuatorTorque];
    this.frictionForce = jointToVec(plantStep.frictionTorque);

    const traceStep = this.worldSpanY() * 0.004;
    if (this.kind === "trajectory") {
      if (policyUpdated || this.desiredTrace.length === 0) {
        const maxPolicySamples = Math.ceil(this.traceWindowSeconds() * this.policyFrequency()) + 2;
        this.pushTracePoint(this.desiredTrace, this.policyTarget.x, this.policySampleTime, maxPolicySamples);
      } else {
        this.pruneTrace(this.desiredTrace);
      }
      if (this.refTrace.length === 0 || length(sub(this.controllerTarget.x, this.refTrace[this.refTrace.length - 1])) > traceStep) {
        this.pushTracePoint(this.refTrace, this.controllerTarget.x, this.time);
      } else {
        this.pruneTrace(this.refTrace);
      }
      if (this.trace.length === 0 || length(sub(this.mass.x, this.trace[this.trace.length - 1])) > traceStep) {
        this.pushTracePoint(this.trace, this.mass.x, this.time);
      } else {
        this.pruneTrace(this.trace);
      }
    } else {
      if (this.trace.length === 0 || length(sub(this.mass.x, this.trace[this.trace.length - 1])) > traceStep) {
        this.pushTracePoint(this.trace, this.mass.x, this.time);
      } else {
        this.pruneTrace(this.trace);
      }
      if (this.desiredTrace.length === 0 || length(sub(target.x, this.desiredTrace[this.desiredTrace.length - 1])) > traceStep) {
        this.pushTracePoint(this.desiredTrace, target.x, this.time);
      } else {
        this.pruneTrace(this.desiredTrace);
      }
      if (this.refTrace.length === 0 || length(sub(this.controllerTarget.x, this.refTrace[this.refTrace.length - 1])) > traceStep) {
        this.pushTracePoint(this.refTrace, this.controllerTarget.x, this.time);
      } else {
        this.pruneTrace(this.refTrace);
      }
    }

    this.pushErrorTrace();
  }

  frame(timestamp) {
    this.resize();
    if (!this.lastTimestamp) this.lastTimestamp = timestamp;
    const elapsed = clamp((timestamp - this.lastTimestamp) / 1000, 0, 0.05);
    this.lastTimestamp = timestamp;
    this.accumulator += elapsed;
    const dt = 1 / CONTROL_HZ;
    while (this.accumulator >= dt) {
      this.step(dt);
      this.accumulator -= dt;
    }
    this.draw();
    this.updateReadout();
    requestAnimationFrame((next) => this.frame(next));
  }

  start() {
    requestAnimationFrame((time) => this.frame(time));
  }

  drawGrid() {
    const ctx = this.ctx;
    const width = this.canvas.width;
    const height = this.canvas.height;
    const dpr = Math.max(1, Math.min(window.devicePixelRatio || 1, 2));
    ctx.fillStyle = "#101820";
    ctx.fillRect(0, 0, width, height);
    ctx.strokeStyle = COLORS.grid;
    ctx.lineWidth = 1;

    const aspect = width / Math.max(1, height);
    const spanY = this.worldSpanY();
    const spanX = spanY * aspect;
    const step = this.gridStep();
    const xStart = Math.floor((-spanX / 2) / step) * step;
    const xEnd = Math.ceil((spanX / 2) / step) * step;
    const yStart = Math.floor((-spanY / 2) / step) * step;
    const yEnd = Math.ceil((spanY / 2) / step) * step;

    for (let x = xStart; x <= xEnd; x += step) {
      const a = this.worldToScreen(vec(x, yStart));
      const b = this.worldToScreen(vec(x, yEnd));
      ctx.beginPath();
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
      ctx.stroke();
    }
    for (let y = yStart; y <= yEnd; y += step) {
      const a = this.worldToScreen(vec(xStart, y));
      const b = this.worldToScreen(vec(xEnd, y));
      ctx.beginPath();
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
      ctx.stroke();
    }

    const xAxisA = this.worldToScreen(vec(xStart, 0));
    const xAxisB = this.worldToScreen(vec(xEnd, 0));
    const yAxisA = this.worldToScreen(vec(0, yStart));
    const yAxisB = this.worldToScreen(vec(0, yEnd));
    ctx.strokeStyle = "rgba(255,255,255,0.18)";
    ctx.beginPath();
    ctx.moveTo(xAxisA.x, xAxisA.y);
    ctx.lineTo(xAxisB.x, xAxisB.y);
    ctx.moveTo(yAxisA.x, yAxisA.y);
    ctx.lineTo(yAxisB.x, yAxisB.y);
    ctx.stroke();

    if (this.kind === "trajectory") {
      ctx.fillStyle = "rgba(255,255,255,0.58)";
      ctx.font = `${10.5 * dpr}px ui-sans-serif, system-ui`;
      ctx.textBaseline = "top";
      for (let x = xStart; x <= xEnd; x += step) {
        if (Math.abs(x) < EPSILON) continue;
        const point = this.worldToScreen(vec(x, 0));
        if (point.x < 4 * dpr || point.x > width - 26 * dpr) continue;
        ctx.fillText(formatNumber(x, 3), point.x + 3 * dpr, xAxisA.y + 5 * dpr);
      }

      ctx.textBaseline = "middle";
      for (let y = yStart; y <= yEnd; y += step) {
        if (Math.abs(y) < EPSILON) continue;
        const point = this.worldToScreen(vec(0, y));
        if (point.y < 14 * dpr || point.y > height - 14 * dpr) continue;
        ctx.fillText(formatNumber(y, 3), yAxisA.x + 5 * dpr, point.y);
      }

      ctx.fillStyle = "rgba(255,255,255,0.74)";
      ctx.font = `${12 * dpr}px ui-sans-serif, system-ui`;
      ctx.textBaseline = "top";
      ctx.fillText("x [m]", Math.min(width - 46 * dpr, xAxisB.x - 42 * dpr), xAxisB.y + 10 * dpr);
      ctx.fillText("y [m]", yAxisB.x + 8 * dpr, Math.max(8 * dpr, yAxisB.y + 8 * dpr));
    }
  }

  drawTrackingErrorPlot() {
    if (!this.errorCtx || !this.errorCanvas) return;

    const ctx = this.errorCtx;
    const width = this.errorCanvas.width;
    const height = this.errorCanvas.height;
    const dpr = Math.max(1, Math.min(window.devicePixelRatio || 1, 2));
    const padLeft = 66 * dpr;
    const padRight = 16 * dpr;
    const padTop = 36 * dpr;
    const padBottom = 38 * dpr;
    const panelGap = 34 * dpr;
    const plotWidth = Math.max(1, width - padLeft - padRight);
    const plotHeight = Math.max(1, (height - padTop - padBottom - panelGap) / 2);
    const period = this.traceWindowSeconds();
    const windowStart = this.time - period;
    const firstVisibleIndex = this.errorTrace.findIndex((point) => point.t >= windowStart);
    const seriesStart = firstVisibleIndex > 0 ? firstVisibleIndex - 1 : 0;
    const visible = firstVisibleIndex === -1
      ? []
      : this.errorTrace.slice(seriesStart).filter((point) => point.t <= this.time);
    const filtered = {
      x: this.lowPassSeries(visible, "x", TRACKING_ERROR_LOWPASS_HZ),
      y: this.lowPassSeries(visible, "y", TRACKING_ERROR_LOWPASS_HZ)
    };
    const maxObserved = [...filtered.x, ...filtered.y].reduce((maxValue, point) => (
      Math.max(maxValue, Math.abs(point.value))
    ), 0);
    const yLimit = Math.max(0.002, this.params.trajectoryAmplitude * 0.15, maxObserved * 1.15);
    const xForTime = (time) => padLeft + ((time - windowStart) / period) * plotWidth;
    const panels = [
      { key: "x", title: "x tracking error", color: COLORS.command, top: padTop },
      { key: "y", title: "y tracking error", color: COLORS.external, top: padTop + plotHeight + panelGap }
    ];
    const tickRatios = [1, 0.5, 0, -0.5, -1];

    ctx.fillStyle = "#101820";
    ctx.fillRect(0, 0, width, height);

    const drawPanel = (panel) => {
      const yForError = (error) => panel.top + (0.5 - error / (2 * yLimit)) * plotHeight;
      ctx.strokeStyle = COLORS.grid;
      ctx.lineWidth = 1;

      for (let i = 0; i <= 4; i += 1) {
        const x = padLeft + (i / 4) * plotWidth;
        ctx.beginPath();
        ctx.moveTo(x, panel.top);
        ctx.lineTo(x, panel.top + plotHeight);
        ctx.stroke();
      }

      for (const ratio of tickRatios) {
        const value = ratio * yLimit;
        const y = yForError(value);
        ctx.beginPath();
        ctx.moveTo(padLeft, y);
        ctx.lineTo(padLeft + plotWidth, y);
        ctx.stroke();
      }

      const zeroY = yForError(0);
      ctx.strokeStyle = "rgba(255,255,255,0.30)";
      ctx.beginPath();
      ctx.moveTo(padLeft, zeroY);
      ctx.lineTo(padLeft + plotWidth, zeroY);
      ctx.stroke();

      const series = filtered[panel.key];
      if (series.length < 2) return;

      ctx.save();
      ctx.beginPath();
      ctx.rect(padLeft, panel.top, plotWidth, plotHeight);
      ctx.clip();
      ctx.strokeStyle = panel.color;
      ctx.lineWidth = 2.5 * dpr;
      ctx.beginPath();
      series.forEach((point, index) => {
        const x = xForTime(point.t);
        const y = yForError(point.value);
        if (index === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
      ctx.stroke();
      ctx.restore();
    };

    for (const panel of panels) drawPanel(panel);

    ctx.fillStyle = "rgba(255,255,255,0.84)";
    ctx.font = `${12 * dpr}px ui-sans-serif, system-ui`;
    ctx.textBaseline = "top";
    ctx.fillText(`${TRACKING_ERROR_LOWPASS_HZ} Hz low-pass tracking error (actual - policy)`, padLeft, 10 * dpr);

    for (const panel of panels) {
      ctx.fillStyle = panel.color;
      ctx.font = `${12 * dpr}px ui-sans-serif, system-ui`;
      ctx.textBaseline = "bottom";
      ctx.fillText(panel.title, padLeft, panel.top - 6 * dpr);

      ctx.fillStyle = "rgba(255,255,255,0.66)";
      ctx.font = `${10.5 * dpr}px ui-sans-serif, system-ui`;
      ctx.textBaseline = "middle";
      for (const ratio of tickRatios) {
        const value = ratio * yLimit;
        const y = panel.top + (0.5 - value / (2 * yLimit)) * plotHeight;
        const label = `${value >= 0 ? "+" : ""}${formatNumber(value, 3)}`;
        ctx.fillText(label, 8 * dpr, y);
      }
      ctx.fillStyle = "rgba(255,255,255,0.46)";
      ctx.fillText("m", 44 * dpr, panel.top + plotHeight + 12 * dpr);
    }

    ctx.fillStyle = "rgba(255,255,255,0.62)";
    ctx.font = `${11 * dpr}px ui-sans-serif, system-ui`;
    ctx.textBaseline = "alphabetic";
    for (let i = 0; i <= 4; i += 1) {
      const x = padLeft + (i / 4) * plotWidth;
      const secondsAgo = period * (1 - i / 4);
      const label = i === 4 ? "now" : `-${formatNumber(secondsAgo, 2)}s`;
      const dx = i === 4 ? -24 * dpr : -10 * dpr;
      ctx.fillText(label, x + dx, height - 10 * dpr);
    }
  }

  drawPolyline(points, color, width = 2, dash = []) {
    if (points.length < 2) return;
    const ctx = this.ctx;
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.setLineDash(dash);
    ctx.beginPath();
    points.forEach((point, index) => {
      const p = this.worldToScreen(point);
      if (index === 0) ctx.moveTo(p.x, p.y);
      else ctx.lineTo(p.x, p.y);
    });
    ctx.stroke();
    ctx.setLineDash([]);
  }

  drawArrow(from, vector, color, gain = 0.01) {
    if (length(vector) * gain < this.worldSpanY() * 0.006) return;
    const ctx = this.ctx;
    const start = this.worldToScreen(from);
    const end = this.worldToScreen(add(from, scale(vector, gain)));
    const angle = Math.atan2(end.y - start.y, end.x - start.x);
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(start.x, start.y);
    ctx.lineTo(end.x, end.y);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(end.x, end.y);
    ctx.lineTo(end.x - 12 * Math.cos(angle - 0.42), end.y - 12 * Math.sin(angle - 0.42));
    ctx.lineTo(end.x - 12 * Math.cos(angle + 0.42), end.y - 12 * Math.sin(angle + 0.42));
    ctx.closePath();
    ctx.fill();
  }

  drawDot(position, radius, fill, stroke = "rgba(255,255,255,0.9)") {
    const ctx = this.ctx;
    const p = this.worldToScreen(position);
    ctx.beginPath();
    ctx.arc(p.x, p.y, radius, 0, TWO_PI);
    ctx.fillStyle = fill;
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = stroke;
    ctx.stroke();
  }

  drawRing(position, radius, color) {
    const ctx = this.ctx;
    const p = this.worldToScreen(position);
    ctx.beginPath();
    ctx.arc(p.x, p.y, radius, 0, TWO_PI);
    ctx.lineWidth = 4;
    ctx.strokeStyle = color;
    ctx.stroke();
    ctx.beginPath();
    ctx.arc(p.x, p.y, Math.max(3, radius - 5), 0, TWO_PI);
    ctx.fillStyle = "#101820";
    ctx.fill();
  }

  drawDiamond(position, radius, fill) {
    const ctx = this.ctx;
    const p = this.worldToScreen(position);
    ctx.beginPath();
    ctx.moveTo(p.x, p.y - radius);
    ctx.lineTo(p.x + radius, p.y);
    ctx.lineTo(p.x, p.y + radius);
    ctx.lineTo(p.x - radius, p.y);
    ctx.closePath();
    ctx.fillStyle = fill;
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = "rgba(0,0,0,0.5)";
    ctx.stroke();
  }

  drawSampleMarkers(points, radius, fill) {
    const ctx = this.ctx;
    ctx.save();
    ctx.globalAlpha = 0.72;
    for (const point of points) {
      const p = this.worldToScreen(point);
      ctx.beginPath();
      ctx.arc(p.x, p.y, radius, 0, TWO_PI);
      ctx.fillStyle = fill;
      ctx.fill();
      ctx.lineWidth = 1;
      ctx.strokeStyle = "rgba(0,0,0,0.45)";
      ctx.stroke();
    }
    ctx.restore();
  }

  drawRobotGrid() {
    const ctx = this.ctx;
    const width = this.canvas.width;
    const height = this.canvas.height;
    const layout = this.robotViewLayout();
    const step = 0.1;
    const limit = Math.ceil(layout.reach / step) * step;

    ctx.fillStyle = "#101820";
    ctx.fillRect(0, 0, width, height);
    ctx.strokeStyle = COLORS.grid;
    ctx.lineWidth = 1;

    for (let x = -limit; x <= limit + EPSILON; x += step) {
      const a = this.robotAbsoluteToScreen(vec(x, -limit), layout);
      const b = this.robotAbsoluteToScreen(vec(x, limit), layout);
      ctx.beginPath();
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
      ctx.stroke();
    }
    for (let y = -limit; y <= limit + EPSILON; y += step) {
      const a = this.robotAbsoluteToScreen(vec(-limit, y), layout);
      const b = this.robotAbsoluteToScreen(vec(limit, y), layout);
      ctx.beginPath();
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
      ctx.stroke();
    }

    const xAxisA = this.robotAbsoluteToScreen(vec(-limit, 0), layout);
    const xAxisB = this.robotAbsoluteToScreen(vec(limit, 0), layout);
    const yAxisA = this.robotAbsoluteToScreen(vec(0, -limit), layout);
    const yAxisB = this.robotAbsoluteToScreen(vec(0, limit), layout);
    ctx.strokeStyle = "rgba(255,255,255,0.22)";
    ctx.beginPath();
    ctx.moveTo(xAxisA.x, xAxisA.y);
    ctx.lineTo(xAxisB.x, xAxisB.y);
    ctx.moveTo(yAxisA.x, yAxisA.y);
    ctx.lineTo(yAxisB.x, yAxisB.y);
    ctx.stroke();
  }

  drawRobotPolyline(points, color, width = 2, dash = []) {
    if (points.length < 2) return;
    const ctx = this.ctx;
    const layout = this.robotViewLayout();
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.setLineDash(dash);
    ctx.beginPath();
    points.forEach((point, index) => {
      const p = this.robotLocalToScreen(point, layout);
      if (index === 0) ctx.moveTo(p.x, p.y);
      else ctx.lineTo(p.x, p.y);
    });
    ctx.stroke();
    ctx.setLineDash([]);
  }

  drawCross(position, radius, color) {
    const ctx = this.ctx;
    const p = this.worldToScreen(position);
    ctx.strokeStyle = color;
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(p.x - radius, p.y);
    ctx.lineTo(p.x + radius, p.y);
    ctx.moveTo(p.x, p.y - radius);
    ctx.lineTo(p.x, p.y + radius);
    ctx.stroke();
  }

  drawRobotCross(position, radius, color) {
    const ctx = this.ctx;
    const p = this.robotLocalToScreen(position);
    ctx.strokeStyle = color;
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(p.x - radius, p.y);
    ctx.lineTo(p.x + radius, p.y);
    ctx.moveTo(p.x, p.y - radius);
    ctx.lineTo(p.x, p.y + radius);
    ctx.stroke();
  }

  drawRobotRing(position, radius, color) {
    const ctx = this.ctx;
    const p = this.robotLocalToScreen(position);
    ctx.beginPath();
    ctx.arc(p.x, p.y, radius, 0, TWO_PI);
    ctx.lineWidth = 4;
    ctx.strokeStyle = color;
    ctx.stroke();
    ctx.beginPath();
    ctx.arc(p.x, p.y, Math.max(3, radius - 5), 0, TWO_PI);
    ctx.fillStyle = "#101820";
    ctx.fill();
  }

  drawRobotDiamond(position, radius, fill) {
    const ctx = this.ctx;
    const p = this.robotLocalToScreen(position);
    ctx.beginPath();
    ctx.moveTo(p.x, p.y - radius);
    ctx.lineTo(p.x + radius, p.y);
    ctx.lineTo(p.x, p.y + radius);
    ctx.lineTo(p.x - radius, p.y);
    ctx.closePath();
    ctx.fillStyle = fill;
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = "rgba(0,0,0,0.5)";
    ctx.stroke();
  }

  drawRobotArrowBetween(from, to, color) {
    const ctx = this.ctx;
    const start = this.robotLocalToScreen(from);
    const end = this.robotLocalToScreen(to);
    if (Math.hypot(end.x - start.x, end.y - start.y) < 7) return;
    const angle = Math.atan2(end.y - start.y, end.x - start.x);
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(start.x, start.y);
    ctx.lineTo(end.x, end.y);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(end.x, end.y);
    ctx.lineTo(end.x - 12 * Math.cos(angle - 0.42), end.y - 12 * Math.sin(angle - 0.42));
    ctx.lineTo(end.x - 12 * Math.cos(angle + 0.42), end.y - 12 * Math.sin(angle + 0.42));
    ctx.closePath();
    ctx.fill();
  }

  drawRobotVectorArrow(from, vector, color, gain = 0.001) {
    if (length(vector) * gain < this.robotViewLayout().reach * 0.006) return;
    this.drawRobotArrowBetween(from, add(from, scale(vector, gain)), color);
  }

  drawRobotLink(start, end, widthStart, widthEnd, dpr) {
    const ctx = this.ctx;
    const dx = end.x - start.x;
    const dy = end.y - start.y;
    const span = Math.hypot(dx, dy);
    if (span < 1) return;

    const ux = dx / span;
    const uy = dy / span;
    const nx = -uy;
    const ny = ux;
    const startInset = Math.min(span * 0.16, widthStart * 0.55);
    const endInset = Math.min(span * 0.16, widthEnd * 0.55);
    const a = { x: start.x + ux * startInset, y: start.y + uy * startInset };
    const b = { x: end.x - ux * endInset, y: end.y - uy * endInset };
    const halfStart = widthStart * 0.5;
    const halfEnd = widthEnd * 0.5;

    const traceBody = () => {
      ctx.beginPath();
      ctx.moveTo(a.x + nx * halfStart, a.y + ny * halfStart);
      ctx.lineTo(b.x + nx * halfEnd, b.y + ny * halfEnd);
      ctx.quadraticCurveTo(end.x, end.y, b.x - nx * halfEnd, b.y - ny * halfEnd);
      ctx.lineTo(a.x - nx * halfStart, a.y - ny * halfStart);
      ctx.quadraticCurveTo(start.x, start.y, a.x + nx * halfStart, a.y + ny * halfStart);
      ctx.closePath();
    };

    ctx.save();
    traceBody();
    ctx.shadowColor = "rgba(0, 0, 0, 0.34)";
    ctx.shadowBlur = 12 * dpr;
    ctx.shadowOffsetY = 5 * dpr;
    const shell = ctx.createLinearGradient(
      start.x + nx * halfStart,
      start.y + ny * halfStart,
      start.x - nx * halfStart,
      start.y - ny * halfStart
    );
    shell.addColorStop(0, "#ffffff");
    shell.addColorStop(0.28, "#edf2f6");
    shell.addColorStop(0.62, "#c8d1da");
    shell.addColorStop(1, "#87939f");
    ctx.fillStyle = shell;
    ctx.fill();
    ctx.shadowColor = "transparent";
    ctx.lineWidth = 1.5 * dpr;
    ctx.strokeStyle = "rgba(255, 255, 255, 0.62)";
    ctx.stroke();

    traceBody();
    ctx.clip();

    ctx.strokeStyle = "rgba(255, 255, 255, 0.48)";
    ctx.lineWidth = 2.2 * dpr;
    ctx.beginPath();
    ctx.moveTo(a.x + nx * halfStart * 0.42, a.y + ny * halfStart * 0.42);
    ctx.lineTo(b.x + nx * halfEnd * 0.38, b.y + ny * halfEnd * 0.38);
    ctx.stroke();

    ctx.strokeStyle = "rgba(70, 82, 94, 0.28)";
    ctx.lineWidth = 1.2 * dpr;
    for (const t of [0.32, 0.68]) {
      const x = a.x + (b.x - a.x) * t;
      const y = a.y + (b.y - a.y) * t;
      const half = (halfStart + (halfEnd - halfStart) * t) * 0.7;
      ctx.beginPath();
      ctx.moveTo(x + nx * half, y + ny * half);
      ctx.lineTo(x - nx * half, y - ny * half);
      ctx.stroke();
    }

    ctx.restore();
  }

  drawRobotJoint(point, radius, variant, dpr) {
    const ctx = this.ctx;
    ctx.save();
    ctx.shadowColor = "rgba(0, 0, 0, 0.38)";
    ctx.shadowBlur = 10 * dpr;
    ctx.shadowOffsetY = 4 * dpr;

    const shell = ctx.createRadialGradient(
      point.x - radius * 0.28,
      point.y - radius * 0.36,
      radius * 0.12,
      point.x,
      point.y,
      radius
    );
    shell.addColorStop(0, "#ffffff");
    shell.addColorStop(0.46, "#e2e8ee");
    shell.addColorStop(0.78, "#aab5c0");
    shell.addColorStop(1, "#626f7b");
    ctx.beginPath();
    ctx.arc(point.x, point.y, radius, 0, TWO_PI);
    ctx.fillStyle = shell;
    ctx.fill();
    ctx.shadowColor = "transparent";
    ctx.lineWidth = 1.5 * dpr;
    ctx.strokeStyle = "rgba(255, 255, 255, 0.64)";
    ctx.stroke();

    ctx.beginPath();
    ctx.arc(point.x, point.y, radius * 0.62, 0, TWO_PI);
    ctx.fillStyle = variant === "end" ? "#f8fbfc" : "#2b3540";
    ctx.fill();
    ctx.lineWidth = 1.2 * dpr;
    ctx.strokeStyle = "rgba(8, 16, 24, 0.6)";
    ctx.stroke();

    ctx.beginPath();
    ctx.arc(point.x - radius * 0.2, point.y - radius * 0.24, radius * 0.18, 0, TWO_PI);
    ctx.fillStyle = "rgba(255, 255, 255, 0.68)";
    ctx.fill();
    ctx.restore();
  }

  drawRobotGripper(end, angle, dpr) {
    const ctx = this.ctx;
    const screenAngle = -angle;
    const palmLength = 18 * dpr;
    const palmWidth = 13 * dpr;
    const fingerLength = 22 * dpr;
    const fingerWidth = 5 * dpr;
    const fingerGap = 16 * dpr;

    ctx.save();
    ctx.translate(end.x, end.y);
    ctx.rotate(screenAngle);
    ctx.shadowColor = "rgba(0, 0, 0, 0.32)";
    ctx.shadowBlur = 8 * dpr;
    ctx.shadowOffsetY = 3 * dpr;

    const metal = ctx.createLinearGradient(-palmLength * 0.4, -palmWidth, -palmLength * 0.4, palmWidth);
    metal.addColorStop(0, "#ffffff");
    metal.addColorStop(0.52, "#d5dde5");
    metal.addColorStop(1, "#8895a1");
    ctx.fillStyle = metal;
    ctx.strokeStyle = "rgba(8, 16, 24, 0.55)";
    ctx.lineWidth = 1.2 * dpr;

    ctx.beginPath();
    ctx.roundRect(-palmLength * 0.52, -palmWidth * 0.5, palmLength, palmWidth, 4 * dpr);
    ctx.fill();
    ctx.stroke();

    ctx.shadowColor = "transparent";
    for (const side of [-1, 1]) {
      const y = side * fingerGap * 0.5;
      ctx.beginPath();
      ctx.roundRect(palmLength * 0.22, y - fingerWidth * 0.5, fingerLength, fingerWidth, 2.5 * dpr);
      ctx.fillStyle = "#dfe6ec";
      ctx.fill();
      ctx.stroke();

      ctx.beginPath();
      ctx.roundRect(palmLength * 0.22 + fingerLength - 5 * dpr, y - fingerWidth * 0.5, 7 * dpr, fingerWidth, 2 * dpr);
      ctx.fillStyle = "#5f6b76";
      ctx.fill();
    }

    ctx.restore();
  }

  drawPlanarArm() {
    const ctx = this.ctx;
    const dpr = Math.max(1, Math.min(window.devicePixelRatio || 1, 2));
    const layout = this.robotViewLayout();
    const endpoints = this.plant.linkEndpoints();
    const q123 = this.plant.q[0] + this.plant.q[1] + this.plant.q[2];
    const base = this.robotAbsoluteToScreen(vec(0, 0), layout);
    const elbow = this.robotAbsoluteToScreen(endpoints.elbow, layout);
    const wrist = this.robotAbsoluteToScreen(endpoints.wrist, layout);
    const end = this.robotLocalToScreen(this.mass.x, layout);
    const frameSize = Math.min(this.canvas.width, this.canvas.height);
    const linkWidth = clamp(frameSize * 0.034, 20 * dpr, 42 * dpr);

    ctx.save();
    ctx.strokeStyle = "rgba(255,255,255,0.16)";
    ctx.lineWidth = 1 * dpr;
    ctx.beginPath();
    ctx.arc(base.x, base.y, layout.reach * layout.scalePx, 0, TWO_PI);
    ctx.stroke();

    this.drawRobotLink(base, elbow, linkWidth * 1.12, linkWidth * 0.92, dpr);
    this.drawRobotLink(elbow, wrist, linkWidth * 0.96, linkWidth * 0.68, dpr);
    this.drawRobotLink(wrist, end, linkWidth * 0.68, linkWidth * 0.42, dpr);
    this.drawRobotGripper(end, q123, dpr);
    this.drawRobotJoint(base, linkWidth * 0.62, "base", dpr);
    this.drawRobotJoint(elbow, linkWidth * 0.54, "elbow", dpr);
    this.drawRobotJoint(wrist, linkWidth * 0.45, "wrist", dpr);
    this.drawRobotJoint(end, linkWidth * 0.42, "end", dpr);
    ctx.restore();
  }

  drawRobotInset() {
    const ctx = this.ctx;
    const dpr = Math.max(1, Math.min(window.devicePixelRatio || 1, 2));
    const size = clamp(Math.min(this.canvas.width, this.canvas.height) * 0.36, 132 * dpr, 168 * dpr);
    const margin = 18 * dpr;
    const boxX = this.canvas.width - margin - size;
    const boxY = margin;
    const originX = boxX + size * 0.5;
    const originY = boxY + size * 0.5;
    const endpoints = this.plant.linkEndpoints();
    const reach = Math.max(EPSILON, this.plant.l1 + this.plant.l2 + this.plant.l3);
    const scalePx = (size * 0.5 - 16 * dpr) / reach;
    const toInset = (point) => ({
      x: originX + point.x * scalePx,
      y: originY - point.y * scalePx
    });
    const elbow = toInset(endpoints.elbow);
    const wrist = toInset(endpoints.wrist);
    const end = toInset(endpoints.tip);

    ctx.save();
    ctx.globalAlpha = 0.84;
    ctx.fillStyle = "rgba(255,255,255,0.08)";
    ctx.strokeStyle = "rgba(255,255,255,0.16)";
    ctx.lineWidth = 1 * dpr;
    ctx.beginPath();
    ctx.roundRect(boxX, boxY, size, size, 8 * dpr);
    ctx.fill();
    ctx.stroke();

    ctx.strokeStyle = "rgba(255,255,255,0.76)";
    ctx.lineWidth = 6 * dpr;
    ctx.lineCap = "round";
    ctx.beginPath();
    ctx.moveTo(originX, originY);
    ctx.lineTo(elbow.x, elbow.y);
    ctx.lineTo(wrist.x, wrist.y);
    ctx.lineTo(end.x, end.y);
    ctx.stroke();

    for (const point of [{ x: originX, y: originY }, elbow, wrist, end]) {
      ctx.beginPath();
      ctx.arc(point.x, point.y, 6 * dpr, 0, TWO_PI);
      ctx.fillStyle = point === end ? COLORS.mass : COLORS.reference;
      ctx.fill();
      ctx.lineWidth = 1.5 * dpr;
      ctx.strokeStyle = "#101820";
      ctx.stroke();
    }
    ctx.restore();
  }

  drawLegend() {
    const ctx = this.ctx;
    const dpr = Math.max(1, Math.min(window.devicePixelRatio || 1, 2));
    const x = 20 * dpr;
    let y = 24 * dpr;
    if (this.kind === "trajectory") {
      ctx.font = `${12 * dpr}px ui-sans-serif, system-ui`;
      ctx.textBaseline = "middle";

      const policyY = y;
      ctx.beginPath();
      ctx.moveTo(x + 9 * dpr, policyY - 7 * dpr);
      ctx.lineTo(x + 16 * dpr, policyY);
      ctx.lineTo(x + 9 * dpr, policyY + 7 * dpr);
      ctx.lineTo(x + 2 * dpr, policyY);
      ctx.closePath();
      ctx.fillStyle = COLORS.command;
      ctx.fill();
      ctx.fillStyle = "rgba(255,255,255,0.82)";
      ctx.fillText("policy target", x + 28 * dpr, policyY);

      y += 20 * dpr;
      ctx.beginPath();
      ctx.arc(x + 9 * dpr, y, 8 * dpr, 0, TWO_PI);
      ctx.lineWidth = 3 * dpr;
      ctx.strokeStyle = COLORS.reference;
      ctx.stroke();
      ctx.fillStyle = "rgba(255,255,255,0.82)";
      ctx.fillText("impedance controller target", x + 28 * dpr, y);

      y += 20 * dpr;
      ctx.beginPath();
      ctx.arc(x + 9 * dpr, y, 7 * dpr, 0, TWO_PI);
      ctx.fillStyle = COLORS.mass;
      ctx.fill();
      ctx.lineWidth = 1.5 * dpr;
      ctx.strokeStyle = "#101820";
      ctx.stroke();
      ctx.fillStyle = "rgba(255,255,255,0.82)";
      ctx.fillText("end effector", x + 28 * dpr, y);
      return;
    }

    const rows = [
      [COLORS.command, "Admittance guidance target"],
      [COLORS.reference, "Impedance controller target"],
      [COLORS.external, "External force"]
    ];
    ctx.font = `${12 * dpr}px ui-sans-serif, system-ui`;
    ctx.textBaseline = "middle";
    for (const [color, label] of rows) {
      ctx.fillStyle = color;
      ctx.fillRect(x, y - 5 * dpr, 18 * dpr, 3 * dpr);
      ctx.fillStyle = "rgba(255,255,255,0.78)";
      ctx.fillText(label, x + 28 * dpr, y - 3 * dpr);
      y += 20 * dpr;
    }
  }

  draw() {
    if (this.kind === "guidance") {
      this.drawRobotGrid();
      this.drawRobotPolyline(this.desiredTrace, "rgba(255, 209, 102, 0.82)", 3, [9, 7]);
      this.drawRobotPolyline(this.refTrace, "rgba(0, 209, 255, 0.88)", 3);
      this.drawPlanarArm();

      this.drawRobotRing(this.ref.x, 11, COLORS.reference);
      if (this.pointer.active) this.drawRobotVectorArrow(this.mass.x, this.externalForce, COLORS.external, 1 / Math.max(EPSILON, this.params.forceGain));
      this.drawLegend();
      return;
    }

    if (this.kind === "trajectory") {
      this.drawRobotGrid();
      this.drawRobotPolyline(this.desiredTrace, "rgba(255, 209, 102, 0.58)", 2);
      this.drawRobotPolyline(this.refTrace, "rgba(0, 209, 255, 0.62)", 2);
      this.drawRobotPolyline(this.trace, "rgba(255,255,255,0.48)", 3);
      this.drawPlanarArm();
      this.drawRobotRing(this.controllerTarget.x, 20, COLORS.reference);
      this.drawRobotDiamond(this.policyTarget.x, 9, COLORS.command);
      this.drawLegend();
      this.drawTrackingErrorPlot();
      return;
    }

    this.drawGrid();
  }

  updateReadout() {
    if (this.kind === "trajectory") {
      this.readout.hidden = false;
      const pointText = (point) => `${formatNumber(point.x, 3)}, ${formatNumber(point.y, 3)} m, theta ${formatNumber(point.theta ?? 0, 2)} rad`;
      const values = [
        ["policy target", `${pointText(this.policyTarget.x)} @ ${formatNumber(this.policyFrequency(), 0)} Hz hold`],
        ["impedance controller target", pointText(this.controllerTarget.x)],
        ["end effector", pointText(this.mass.x)],
        ["Cartesian wrench", `${formatNumber(length(this.netForce), 1)} N, ${formatNumber(Math.abs(this.netForce.theta ?? 0), 1)} N m`],
        ["joint torque", `${formatNumber(jointNorm(this.appliedTorque), 1)} N m`]
      ];
      this.readout.innerHTML = values
        .map(([label, value]) => `<div><span>${label}</span><strong>${value}</strong></div>`)
        .join("");
      return;
    }
    this.readout.hidden = true;
  }
}

class ReplayBuffer {
  constructor(capacity) {
    this.capacity = Math.max(1, Math.floor(capacity));
    this.items = [];
  }

  get size() {
    return this.items.length;
  }

  setCapacity(capacity) {
    this.capacity = Math.max(1, Math.floor(capacity));
    while (this.items.length > this.capacity) this.items.shift();
  }

  clear() {
    this.items = [];
  }

  push(transition) {
    this.items.push({
      observation: [...transition.observation],
      action: [...transition.action],
      nextObservation: [...transition.nextObservation],
      reward: transition.reward,
      done: transition.done,
      mask: "mask" in transition ? transition.mask : transition.done ? 0 : 1,
      intervened: transition.intervened,
      source: transition.source
    });
    while (this.items.length > this.capacity) this.items.shift();
  }

  sample(count, rng) {
    if (this.items.length === 0 || count <= 0) return [];
    return Array.from({ length: count }, () => {
      const index = Math.floor(rng.uniform() * this.items.length);
      return this.items[Math.min(this.items.length - 1, index)];
    });
  }
}

const RL_WORKER_VERSION = "rl-demo-64-net-overlay-current-20260522";
const RL_SAC_CONFIG = {
  actorHidden: [64, 64],
  criticHidden: [64, 64],
  actorLr: 3e-4,
  criticLr: 3e-4,
  alphaLr: 3e-4,
  targetTau: 0.005,
  logStdMin: -5,
  logStdMax: 2,
  initialLogStd: -0.5,
  gradClip: 100
};

function rlDenseSnapshotForward(layer, input, activation = "linear") {
  const output = Array.from({ length: layer.outputDim }, () => 0);
  for (let o = 0; o < layer.outputDim; o += 1) {
    let value = layer.b[o] || 0;
    const offset = o * layer.inputDim;
    for (let i = 0; i < layer.inputDim; i += 1) value += (layer.w[offset + i] || 0) * (input[i] || 0);
    output[o] = activation === "tanh" ? Math.tanh(value) : value;
  }
  return output;
}

function rlActorSnapshotAction(snapshot, obs, rng = null, noiseScale = 0) {
  if (!snapshot?.actor) return Array.from({ length: RL_ACTION_DIM }, () => 0);
  const actor = snapshot.actor;
  const h1 = rlDenseSnapshotForward(actor.h1, obs, "tanh");
  const h2 = rlDenseSnapshotForward(actor.h2, h1, "tanh");
  const mean = rlDenseSnapshotForward(actor.mean, h2);
  const rawLogStd = rlDenseSnapshotForward(actor.logStd, h2);
  return mean.map((value, index) => {
    let preTanh = value;
    if (rng && noiseScale > 0) {
      const logStd = clamp(rawLogStd[index] || 0, snapshot.logStdMin ?? -5, snapshot.logStdMax ?? 2);
      preTanh += Math.exp(logStd) * rng.gaussian() * noiseScale;
    }
    return clamp(Math.tanh(preTanh), -1, 1);
  });
}

class WorkerRLPDLearner {
  constructor(obsDim, actionDim, seed = RL_REACH_DEFAULTS.seed, options = {}) {
    this.obsDim = obsDim;
    this.actionDim = actionDim;
    this.seed = seed >>> 0;
    this.onlineCapacity = Math.max(1, Math.floor(options.onlineCapacity || RL_REACH_DEFAULTS.onlineReplayCapacity));
    this.demoCapacity = Math.max(1, Math.floor(options.demoCapacity || RL_REACH_DEFAULTS.demoReplayCapacity));
    this.onStats = typeof options.onStats === "function" ? options.onStats : () => {};
    this.rng = new SeededNoise(this.seed);
    this.generation = 0;
    this.snapshot = null;
    this.updateCount = 0;
    this.onlineSize = 0;
    this.demoSize = 0;
    this.trainingBusy = false;
    this.pendingUpdates = 0;
    this.lastTrainOptions = null;
    this.workerError = "";
    this.diagnostics = this.emptyDiagnostics();
    this.createWorker();
    this.initialize(true);
  }

  emptyDiagnostics() {
    return {
      criticLoss: 0,
      actorLoss: 0,
      temperatureLoss: 0,
      entropy: 0,
      alpha: 0.01
    };
  }

  createWorker() {
    if (typeof Worker === "undefined") {
      this.workerError = "worker unavailable";
      return;
    }
    try {
      const url = new URL(`rl_worker.js?v=${RL_WORKER_VERSION}`, window.location.href);
      this.worker = new Worker(url.href, { name: "rl-sac-worker" });
      this.worker.onmessage = (event) => this.handleMessage(event.data || {});
      this.worker.onerror = (event) => {
        this.workerError = event.message || "worker error";
        console.warn("RL worker error", event);
        this.trainingBusy = false;
        this.pendingUpdates = 0;
        this.publishStats();
      };
    } catch (error) {
      this.workerError = error?.message || "worker failed";
      console.warn("RL worker failed to start", error);
    }
  }

  initialize(clearReplay) {
    this.generation += 1;
    this.snapshot = null;
    this.updateCount = 0;
    this.trainingBusy = false;
    this.pendingUpdates = 0;
    this.diagnostics = this.emptyDiagnostics();
    this.post({
      type: this.generation === 1 ? "init" : "reset",
      clearReplay,
      obsDim: this.obsDim,
      actionDim: this.actionDim,
      seed: this.seed,
      onlineCapacity: this.onlineCapacity,
      demoCapacity: this.demoCapacity,
      config: RL_SAC_CONFIG
    });
    this.publishStats();
  }

  post(message) {
    if (!this.worker) return false;
    this.worker.postMessage({ ...message, generation: this.generation });
    return true;
  }

  handleMessage(data) {
    if (data.generation !== this.generation) return;
    if (Number.isFinite(Number(data.updateCount))) this.updateCount = Number(data.updateCount);
    if (Number.isFinite(Number(data.onlineSize))) this.onlineSize = Number(data.onlineSize);
    if (Number.isFinite(Number(data.demoSize))) this.demoSize = Number(data.demoSize);
    if (data.diagnostics) this.diagnostics = data.diagnostics;
    if (data.type === "snapshot") this.snapshot = data.snapshot || this.snapshot;
    if (data.type === "trained") {
      this.trainingBusy = false;
      this.flushTraining();
    }
    this.publishStats();
  }

  publishStats() {
    this.onStats({
      updateCount: this.updateCount,
      diagnostics: this.diagnostics,
      onlineSize: this.onlineSize,
      demoSize: this.demoSize,
      snapshotReady: Boolean(this.snapshot),
      workerError: this.workerError
    });
  }

  reseed(seed, options = {}) {
    this.seed = seed >>> 0;
    this.rng = new SeededNoise(this.seed);
    this.initialize(Boolean(options.clearReplay));
  }

  setCapacity(onlineCapacity, demoCapacity) {
    this.onlineCapacity = Math.max(1, Math.floor(onlineCapacity || this.onlineCapacity));
    this.demoCapacity = Math.max(1, Math.floor(demoCapacity || this.demoCapacity));
    this.post({
      type: "capacity",
      onlineCapacity: this.onlineCapacity,
      demoCapacity: this.demoCapacity
    });
  }

  pushTransition(buffer, transition) {
    this.post({
      type: "transition",
      buffer,
      transition: {
        observation: transition.observation,
        action: transition.action,
        nextObservation: transition.nextObservation,
        reward: transition.reward,
        done: transition.done,
        mask: "mask" in transition ? transition.mask : transition.done ? 0 : 1,
        intervened: transition.intervened,
        source: transition.source
      }
    });
  }

  action(obs, noise = 0) {
    return rlActorSnapshotAction(this.snapshot, obs, this.rng, Math.max(0, Number(noise) || 0));
  }

  train(options) {
    const updates = clamp(Math.floor(Number(options.updates) || 0), 0, 128);
    if (updates <= 0) return;
    this.lastTrainOptions = {
      batchSize: clamp(Math.floor(Number(options.batchSize) || RL_REACH_DEFAULTS.batchSize), 2, 512),
      trainingStarts: clamp(Math.floor(Number(options.trainingStarts) || 0), 0, 1000000),
      discount: clamp(Number.isFinite(Number(options.discount)) ? Number(options.discount) : RL_REACH_DEFAULTS.discount, 0, 0.999),
      publishPeriod: Math.max(1, Math.floor(Number(options.publishPeriod) || RL_REACH_DEFAULTS.policyPublishPeriod))
    };
    this.pendingUpdates = clamp(this.pendingUpdates + updates, 0, 1024);
    this.flushTraining();
  }

  flushTraining() {
    if (this.trainingBusy || this.pendingUpdates <= 0 || !this.lastTrainOptions) return;
    const updates = Math.min(128, this.pendingUpdates);
    this.pendingUpdates -= updates;
    this.trainingBusy = true;
    const posted = this.post({
      type: "train",
      updates,
      ...this.lastTrainOptions
    });
    if (!posted) {
      this.trainingBusy = false;
      this.pendingUpdates = 0;
    }
  }

  cancelTrainingQueue() {
    this.pendingUpdates = 0;
  }

  isTrainingActive() {
    return this.trainingBusy || this.pendingUpdates > 0;
  }
}

class RLReachDemo {
  constructor(canvas, learningCanvas, actionCanvas, readout, controls, runControls, evalReport, stateEls, spacemouse) {
    this.canvas = canvas;
    this.ctx = canvas.getContext("2d");
    this.learningCanvas = learningCanvas;
    this.learningCtx = learningCanvas.getContext("2d");
    this.actionCanvas = actionCanvas;
    this.actionCtx = actionCanvas.getContext("2d");
    this.readout = readout;
    this.controls = controls;
    this.runControls = runControls;
    this.evalReport = evalReport;
    this.stateEls = stateEls;
    this.spacemouse = spacemouse;
    this.params = { ...RL_REACH_DEFAULTS };
    this.controlParams = makeState({
      stack: "C1",
      mass: 1,
      policyFrequency: this.params.policyHz
    });
    this.plant = new ThreeDofRobotPlant(this.controlParams);
    this.ref = new ReferenceGenerator();
    this.impedance = new CartesianImpedanceController();
    this.admittance = new AdmittanceController();
    this.rng = new SeededNoise(this.params.seed);
    this.onlineReplay = new ReplayBuffer(this.params.onlineReplayCapacity);
    this.demoReplay = new ReplayBuffer(this.params.demoReplayCapacity);
    this.trainingUpdates = 0;
    this.learnerDiagnostics = { criticLoss: 0, actorLoss: 0, entropy: 0, alpha: 0.01 };
    this.learnerSnapshotReady = false;
    this.learnerWorkerError = "";
    this.learner = new WorkerRLPDLearner(RL_OBSERVATION_DIM, RL_ACTION_DIM, this.params.seed, {
      onlineCapacity: this.params.onlineReplayCapacity,
      demoCapacity: this.params.demoReplayCapacity,
      onStats: (stats) => {
        this.trainingUpdates = stats.updateCount;
        this.learnerDiagnostics = stats.diagnostics || this.learnerDiagnostics;
        this.learnerSnapshotReady = stats.snapshotReady;
        this.learnerWorkerError = stats.workerError || "";
        if (this.actionButtons) this.updateUi();
      }
    });
    this.mode = "idle";
    this.previousMode = "idle";
    this.manualControlParams = new Set();
    this.showPolicyField = true;
    this.policyFieldCache = null;
    this.pointer = { active: false, inside: false, x: 0, y: 0 };
    this.spaceMouseVector = [0, 0];
    this.spaceMouseDragging = false;
    this.mass = { x: vec(), v: vec(), a: vec() };
    this.measuredMass = { x: vec(), v: vec(), a: vec() };
    this.controllerTarget = { x: vec(), v: vec(), a: vec(), jerk: vec() };
    this.policyTarget = vec();
    this.lastExecutedDesiredPosition = vec();
    this.externalForce = vec();
    this.currentStep = null;
    this.currentAction = [0, 0];
    this.previousAction = [0, 0];
    this.time = 0;
    this.accumulator = 0;
    this.lastTimestamp = 0;
    this.nextPolicyTime = 0;
    this.episodeStep = 0;
    this.episodeReturn = 0;
    this.episodeInterventions = 0;
    this.episodeSuccessLatched = false;
    this.episodeMinDistance = Infinity;
    this.episodeIndex = 0;
    this.interventions = 0;
    this.demoEpisodes = 0;
    this.currentDemoEpisodeSamples = 0;
    this.evalQueue = 0;
    this.evalBatch = [];
    this.evalHistory = [];
    this.returnHistory = [];
    this.distanceHistory = [];
    this.interventionHistory = [];
    this.trajectory = [];
    this.policyTargets = [];
    this.statusMessage = "idle";
    this.setupPointer();
    this.setupSpaceMouse();
    this.renderControls();
    this.resetEpisode();
    this.updateUi();
  }

  setupPointer() {
    this.canvas.addEventListener("pointerdown", (event) => {
      this.canvas.setPointerCapture(event.pointerId);
      this.pointer.active = this.mode !== "evaluating";
      this.pointer.inside = true;
      this.updatePointer(event);
    });
    this.canvas.addEventListener("pointermove", (event) => {
      this.pointer.inside = true;
      this.updatePointer(event);
    });
    this.canvas.addEventListener("pointerup", (event) => {
      this.pointer.active = false;
      this.updatePointer(event);
    });
    this.canvas.addEventListener("pointerleave", () => {
      this.pointer.inside = false;
      this.pointer.active = false;
    });
  }

  setupSpaceMouse() {
    this.joystick = this.spacemouse.querySelector("[data-rl-joystick]");
    this.joystickKnob = this.spacemouse.querySelector("[data-rl-joystick-knob]");
    if (!this.joystick || !this.joystickKnob) return;

    const setJoystick = (x, y) => {
      this.spaceMouseVector = [clamp(x, -1, 1), clamp(y, -1, 1)];
      const rect = this.joystick.getBoundingClientRect();
      const travel = Math.max(0, rect.width * 0.5 - this.joystickKnob.getBoundingClientRect().width * 0.5 - 6);
      this.joystickKnob.style.transform = `translate(-50%, -50%) translate(${this.spaceMouseVector[0] * travel}px, ${-this.spaceMouseVector[1] * travel}px)`;
      this.joystick.dataset.active = this.isSpaceMouseActive() ? "true" : "false";
    };

    const setFromEvent = (event) => {
      if (this.mode === "evaluating") return;
      event.preventDefault();
      const rect = this.joystick.getBoundingClientRect();
      const radius = Math.max(EPSILON, rect.width * 0.5);
      const x = ((event.clientX - rect.left) - radius) / radius;
      const y = (radius - (event.clientY - rect.top)) / radius;
      setJoystick(x, y);
    };

    const release = () => {
      this.spaceMouseDragging = false;
      setJoystick(0, 0);
    };

    this.joystick.addEventListener("pointerdown", (event) => {
      if (this.mode === "evaluating") return;
      this.spaceMouseDragging = true;
      if (this.joystick.setPointerCapture) this.joystick.setPointerCapture(event.pointerId);
      setFromEvent(event);
    });
    this.joystick.addEventListener("pointermove", (event) => {
      if (this.spaceMouseDragging) setFromEvent(event);
    });
    this.joystick.addEventListener("pointerup", release);
    this.joystick.addEventListener("pointercancel", release);
    this.joystick.addEventListener("lostpointercapture", release);
    this.joystick.addEventListener("blur", release);
    this.joystick.addEventListener("keydown", (event) => {
      if (this.mode === "evaluating") return;
      const step = event.shiftKey ? 1 : 0.2;
      if (event.key === "ArrowRight") setJoystick(this.spaceMouseVector[0] + step, this.spaceMouseVector[1]);
      else if (event.key === "ArrowLeft") setJoystick(this.spaceMouseVector[0] - step, this.spaceMouseVector[1]);
      else if (event.key === "ArrowUp") setJoystick(this.spaceMouseVector[0], this.spaceMouseVector[1] + step);
      else if (event.key === "ArrowDown") setJoystick(this.spaceMouseVector[0], this.spaceMouseVector[1] - step);
      else if (event.key === " " || event.key === "Escape") release();
      else return;
      event.preventDefault();
    });
  }

  updatePointer(event) {
    const rect = this.canvas.getBoundingClientRect();
    const px = event.clientX - rect.left;
    const py = event.clientY - rect.top;
    const world = this.screenToRobotLocal(px, py, rect.width, rect.height);
    this.pointer.x = world.x;
    this.pointer.y = world.y;
  }

  renderControls() {
    this.controls.innerHTML = "";
    this.runControls.innerHTML = "";

    const actions = document.createElement("section");
    actions.className = "control-group";
    const actionTitle = document.createElement("h3");
    actionTitle.textContent = "Run controls";
    const actionGrid = document.createElement("div");
    actionGrid.className = "rl-actions";
    const buttonSpecs = [
      ["Reset", "dark", () => this.resetRun()],
      ["Clear data", "", () => this.clearData()],
      ["Provide demonstration", "primary", () => this.toggleDemonstration()],
      ["Start training", "primary", () => this.startTraining()],
      ["Pause training", "", () => this.pauseTraining()],
      ["Evaluate policy", "warn", () => this.startEvaluation()]
    ];
    this.actionButtons = {};
    for (const [label, variant, handler] of buttonSpecs) {
      const button = document.createElement("button");
      button.type = "button";
      button.className = `rl-action-button ${variant}`.trim();
      button.textContent = label;
      button.addEventListener("click", handler);
      this.actionButtons[label] = button;
      actionGrid.append(button);
    }
    actions.append(actionTitle, actionGrid);
    this.runControls.append(actions);

    const display = document.createElement("section");
    display.className = "control-group";
    const displayTitle = document.createElement("h3");
    displayTitle.textContent = "Display";
    const policyFieldToggle = document.createElement("label");
    policyFieldToggle.className = "control-row checkbox-control-row";
    const policyFieldLabel = document.createElement("span");
    policyFieldLabel.className = "control-label";
    const policyFieldText = document.createElement("span");
    policyFieldText.textContent = "Show policy field";
    const policyFieldValue = document.createElement("span");
    policyFieldValue.className = "control-value";
    policyFieldValue.textContent = this.showPolicyField ? "on" : "off";
    policyFieldLabel.append(policyFieldText, policyFieldValue);
    const policyFieldInput = document.createElement("input");
    policyFieldInput.type = "checkbox";
    policyFieldInput.checked = this.showPolicyField;
    policyFieldInput.addEventListener("input", () => {
      this.showPolicyField = policyFieldInput.checked;
      policyFieldValue.textContent = this.showPolicyField ? "on" : "off";
    });
    policyFieldToggle.append(policyFieldLabel, policyFieldInput);
    display.append(displayTitle, policyFieldToggle);
    this.controls.append(display);

    const config = document.createElement("section");
    config.className = "control-group";
    const configTitle = document.createElement("h3");
    configTitle.textContent = "Task and learner";
    const grid = document.createElement("div");
    grid.className = "rl-config-grid";
    const specs = [
      ["episodeLength", "Episode length", 10, 400, 1],
      ["goalX", "Goal x (base)", -0.65, 0.65, 0.005],
      ["goalY", "Goal y (base)", -0.65, 0.65, 0.005],
      ["successThreshold", "Success threshold", 0.005, 0.08, 0.001],
      ["actionScale", "Action scale", 0.001, 0.08, 0.001],
      ["resetRange", "Random reset range", 0, 0.14, 0.005],
      ["obstacleX", "Obstacle x (base)", -0.65, 0.65, 0.005],
      ["obstacleY", "Obstacle y (base)", -0.65, 0.65, 0.005],
      ["obstacleWidth", "Obstacle width", 0.02, 0.5, 0.005],
      ["obstacleHeight", "Obstacle height", 0.02, 0.5, 0.005],
      ["policyHz", "Policy rate", 1, 30, 1],
      ["batchSize", "Batch size", 4, 512, 1],
      ["onlineReplayCapacity", "Online capacity", 50, 500000, 50],
      ["demoReplayCapacity", "Demo capacity", 20, 500000, 20],
      ["trainingStarts", "Training start size", 0, 5000, 10],
      ["updatesPerStep", "Updates per step", 0, 16, 1],
      ["policyPublishPeriod", "Publish interval", 1, 500, 1],
      ["discount", "Discount", 0, 0.999, 0.001],
      ["explorationNoise", "Exploration noise", 0, 0.8, 0.01],
      ["seed", "Random seed", 0, 9999, 1]
    ];
    this.configInputs = {};
    for (const [key, label, min, max, step] of specs) {
      const row = document.createElement("label");
      const text = document.createElement("span");
      text.textContent = label;
      const input = document.createElement("input");
      input.type = "number";
      input.min = String(min);
      input.max = String(max);
      input.step = String(step);
      input.value = String(this.params[key]);
      input.addEventListener("input", () => this.updateParam(key, input));
      this.configInputs[key] = input;
      row.append(text, input);
      grid.append(row);
    }
    const note = document.createElement("p");
    note.className = "rl-buffer-note";
    note.textContent = "Goal and obstacle coordinates are expressed in the robot-base frame. Defaults use 10 Hz actions, 100-step episodes, 0.01 m translational action scale, 0.05 m random reset, batch 256, replay capacity 200000, discount 0.97, training start 100, and 50-step network publish cadence.";
    config.append(configTitle, grid, note);
    this.controls.append(config);

    this.renderControllerControls();
  }

  controllerGroups() {
    return [
      { title: "Admittance", controls: CONTROL_GROUPS.admittance },
      { title: "Reference generator", controls: CONTROL_GROUPS.reference },
      { title: "Impedance controller", controls: controlsForStack(this.controlParams.stack) }
    ];
  }

  renderControllerControls() {
    for (const group of this.controllerGroups()) {
      const section = document.createElement("section");
      section.className = "control-group";
      const title = document.createElement("h3");
      title.textContent = group.title;
      section.append(title);

      for (const spec of group.controls) {
        const row = document.createElement("label");
        row.className = "control-row";

        const label = document.createElement("span");
        label.className = "control-label";
        const text = document.createElement("span");
        text.textContent = spec.label;
        const value = document.createElement("span");
        value.className = "control-value";
        value.textContent = formatControlValue(this.controlParams[spec.key], spec.unit);
        label.append(text, value);

        const input = document.createElement("input");
        input.type = "range";
        input.min = String(spec.min);
        input.max = String(spec.max);
        input.step = String(spec.step);
        input.value = String(this.controlParams[spec.key]);
        input.addEventListener("input", () => {
          this.controlParams[spec.key] = Number(input.value);
          this.manualControlParams.add(spec.key);
          value.textContent = formatControlValue(this.controlParams[spec.key], spec.unit);
        });

        row.append(label, input);
        section.append(row);
      }

      this.controls.append(section);
    }
  }

  updateParam(key, input) {
    const value = Number(input.value);
    if (!Number.isFinite(value)) return;
    this.params[key] = value;
    if (key === "policyHz") {
      this.controlParams.policyFrequency = this.policyHz();
    }
    if (key === "onlineReplayCapacity") {
      this.onlineReplay.setCapacity(value);
      this.learner.setCapacity(value, this.params.demoReplayCapacity);
    }
    if (key === "demoReplayCapacity") {
      this.demoReplay.setCapacity(value);
      this.learner.setCapacity(this.params.onlineReplayCapacity, value);
    }
    if (key === "seed") {
      this.rng = new SeededNoise(value >>> 0);
      this.learner.reseed(value >>> 0, { clearReplay: false });
      this.resetEpisode();
    }
    if ([
      "goalX",
      "goalY",
      "successThreshold",
      "actionScale",
      "resetRange",
      "episodeLength",
      "obstacleX",
      "obstacleY",
      "obstacleWidth",
      "obstacleHeight"
    ].includes(key)) {
      this.updateUi();
    }
  }

  policyHz() {
    return clamp(Math.floor(Number(this.params.policyHz) || DEFAULT_POLICY_HZ), 1, 30);
  }

  policyPeriod() {
    return 1 / this.policyHz();
  }

  obstacleRect(includeMargin = false) {
    const margin = includeMargin ? Math.max(0, Number(this.params.obstacleMargin) || 0) : 0;
    const width = clamp(
      Math.abs(Number(this.params.obstacleWidth) || RL_REACH_DEFAULTS.obstacleWidth),
      0.02,
      Math.max(0.02, this.plant.maxReach * 2)
    );
    const height = clamp(
      Math.abs(Number(this.params.obstacleHeight) || RL_REACH_DEFAULTS.obstacleHeight),
      0.02,
      Math.max(0.02, this.plant.maxReach * 2)
    );
    const centerBaseX = clamp(
      Number(this.params.obstacleX) || 0,
      -this.plant.maxReach,
      this.plant.maxReach
    );
    const centerBaseY = clamp(
      Number(this.params.obstacleY) || 0,
      -this.plant.maxReach,
      this.plant.maxReach
    );
    const center = poseError(vec(centerBaseX, centerBaseY, this.plant.home.theta), this.plant.home);
    return {
      minX: center.x - width * 0.5 - margin,
      maxX: center.x + width * 0.5 + margin,
      minY: center.y - height * 0.5 - margin,
      maxY: center.y + height * 0.5 + margin
    };
  }

  isInsideObstacle(point, includeMargin = true) {
    const rect = this.obstacleRect(includeMargin);
    return point.x >= rect.minX
      && point.x <= rect.maxX
      && point.y >= rect.minY
      && point.y <= rect.maxY;
  }

  projectOutsideObstacle(point) {
    if (!this.isInsideObstacle(point)) return { ...point, theta: point.theta ?? 0 };
    const rect = this.obstacleRect(true);
    const epsilon = 1e-6;
    const distances = [
      { side: "left", value: Math.abs(point.x - rect.minX) },
      { side: "right", value: Math.abs(rect.maxX - point.x) },
      { side: "bottom", value: Math.abs(point.y - rect.minY) },
      { side: "top", value: Math.abs(rect.maxY - point.y) }
    ].sort((a, b) => a.value - b.value);
    const projected = { ...point, theta: point.theta ?? 0 };
    switch (distances[0].side) {
      case "left":
        projected.x = rect.minX - epsilon;
        break;
      case "right":
        projected.x = rect.maxX + epsilon;
        break;
      case "bottom":
        projected.y = rect.minY - epsilon;
        break;
      case "top":
      default:
        projected.y = rect.maxY + epsilon;
        break;
    }
    return projected;
  }

  nearestObstacleSide(point, rect = this.obstacleRect(true)) {
    if (point.x <= rect.minX && point.y >= rect.minY && point.y <= rect.maxY) return "left";
    if (point.x >= rect.maxX && point.y >= rect.minY && point.y <= rect.maxY) return "right";
    if (point.y <= rect.minY && point.x >= rect.minX && point.x <= rect.maxX) return "bottom";
    if (point.y >= rect.maxY && point.x >= rect.minX && point.x <= rect.maxX) return "top";

    const distances = [
      { side: "left", value: Math.abs(point.x - rect.minX) },
      { side: "right", value: Math.abs(point.x - rect.maxX) },
      { side: "bottom", value: Math.abs(point.y - rect.minY) },
      { side: "top", value: Math.abs(point.y - rect.maxY) }
    ].sort((a, b) => a.value - b.value);
    return distances[0].side;
  }

  slideAlongObstacle(start, to, side, rect = this.obstacleRect(true)) {
    const epsilon = 1e-6;
    const result = { ...to, theta: to.theta ?? 0 };
    switch (side) {
      case "left":
        result.x = Math.min(result.x, rect.minX - epsilon);
        break;
      case "right":
        result.x = Math.max(result.x, rect.maxX + epsilon);
        break;
      case "bottom":
        result.y = Math.min(result.y, rect.minY - epsilon);
        break;
      case "top":
      default:
        result.y = Math.max(result.y, rect.maxY + epsilon);
        break;
    }
    return result;
  }

  constrainObstacleSegment(from, to) {
    const start = this.projectOutsideObstacle(from);
    const rect = this.obstacleRect(true);
    const dx = to.x - start.x;
    const dy = to.y - start.y;
    let tEnter = 0;
    let tExit = 1;
    let entrySide = null;

    if (this.isInsideObstacle(to)) {
      return this.slideAlongObstacle(start, to, this.nearestObstacleSide(start, rect), rect);
    }

    const updateInterval = (origin, direction, minValue, maxValue, minSide, maxSide) => {
      if (Math.abs(direction) < EPSILON) {
        return origin < minValue || origin > maxValue ? false : true;
      }
      const t1 = (minValue - origin) / direction;
      const t2 = (maxValue - origin) / direction;
      const near = Math.min(t1, t2);
      const side = t1 <= t2 ? minSide : maxSide;
      if (near > tEnter) {
        tEnter = near;
        entrySide = side;
      }
      tExit = Math.min(tExit, Math.max(t1, t2));
      return tEnter <= tExit;
    };

    const intersects = updateInterval(start.x, dx, rect.minX, rect.maxX, "left", "right")
      && updateInterval(start.y, dy, rect.minY, rect.maxY, "bottom", "top")
      && tExit >= 0
      && tEnter <= 1;

    if (!intersects || tEnter <= 0) return to;
    return this.slideAlongObstacle(start, to, entrySide || this.nearestObstacleSide(start, rect), rect);
  }

  constrainTcpPoint(point) {
    const workspacePoint = this.plant.clampLocalPositionTarget(vec(point.x, point.y, 0));
    const projected = this.projectOutsideObstacle(workspacePoint);
    return this.plant.clampLocalPositionTarget(vec(projected.x, projected.y, 0));
  }

  constrainTcpTarget(from, to) {
    const start = this.constrainTcpPoint(from);
    const end = this.plant.clampLocalPositionTarget(vec(to.x, to.y, 0));
    const clipped = this.constrainObstacleSegment(start, end);
    const projected = this.projectOutsideObstacle(clipped);
    return this.plant.clampLocalPositionTarget(vec(projected.x, projected.y, 0));
  }

  goal() {
    const limit = Math.max(0.01, this.plant.maxReach);
    const absoluteGoal = vec(
      clamp(Number(this.params.goalX) || 0, -limit, limit),
      clamp(Number(this.params.goalY) || 0, -limit, limit),
      this.plant.home.theta
    );
    return this.constrainTcpPoint(poseError(absoluteGoal, this.plant.home));
  }

  successThreshold() {
    return clamp(Number(this.params.successThreshold) || RL_REACH_DEFAULTS.successThreshold, 0.002, 0.12);
  }

  actionScale() {
    return clamp(Number(this.params.actionScale) || RL_REACH_DEFAULTS.actionScale, 0.001, 0.12);
  }

  resetRange() {
    return clamp(Number(this.params.resetRange) || 0, 0, 0.18);
  }

  randomResetPose() {
    const range = this.resetRange();
    const x = (this.rng.uniform() * 2 - 1) * range;
    const y = (this.rng.uniform() * 2 - 1) * range;
    return this.constrainTcpPoint(vec(x, y, 0));
  }

  clearInterventionInputs() {
    this.pointer.active = false;
    this.externalForce = vec();
    this.spaceMouseVector = [0, 0];
    this.spaceMouseDragging = false;
    if (this.joystick) this.joystick.dataset.active = "false";
    if (this.joystickKnob) this.joystickKnob.style.transform = "translate(-50%, -50%)";
  }

  resetRun() {
    if (this.mode === "demonstration") this.finishDemoEpisode("demonstration episode recorded");
    this.learner.cancelTrainingQueue();
    this.mode = "idle";
    this.previousMode = "idle";
    this.evalQueue = 0;
    this.evalBatch = [];
    this.statusMessage = "idle";
    this.evalReport.textContent = "";
    this.clearInterventionInputs();
    this.resetEpisode();
  }

  resetEpisode(initialPose = null) {
    this.clearInterventionInputs();
    const resetPose = initialPose
      ? this.constrainTcpPoint(vec(initialPose.x, initialPose.y, 0))
      : this.randomResetPose();
    this.time = 0;
    this.accumulator = 0;
    this.nextPolicyTime = 0;
    this.episodeStep = 0;
    this.episodeReturn = 0;
    this.episodeInterventions = 0;
    this.episodeSuccessLatched = false;
    this.currentDemoEpisodeSamples = 0;
    this.currentStep = null;
    this.currentAction = [0, 0];
    this.previousAction = [0, 0];
    this.controlParams.policyFrequency = this.policyHz();
    this.plant.resetWithParams(this.controlParams, resetPose);
    this.mass = this.plant.trueState();
    this.measuredMass = this.plant.measuredState();
    this.ref.reset(this.mass.x);
    this.impedance.reset();
    this.admittance.reset(this.mass.x);
    this.controllerTarget = { x: { ...this.mass.x }, v: vec(), a: vec(), jerk: vec() };
    this.policyTarget = { ...this.mass.x };
    this.lastExecutedDesiredPosition = { ...this.mass.x };
    this.externalForce = vec();
    this.trajectory = [tracePoint(this.mass.x, this.time)];
    this.policyTargets = [tracePoint(this.policyTarget, this.time)];
    this.episodeMinDistance = length(sub(this.goal(), this.mass.x));
    if (this.episodeMinDistance <= this.successThreshold()) this.episodeSuccessLatched = true;
    this.startPolicyStep();
    this.updateUi();
  }

  clearData() {
    const seedValue = Number(this.params.seed);
    const seed = (Number.isFinite(seedValue) ? seedValue : RL_REACH_DEFAULTS.seed) >>> 0;
    this.onlineReplay.clear();
    this.demoReplay.clear();
    this.learner.cancelTrainingQueue();
    this.learner.reseed(seed, { clearReplay: true });
    this.rng = new SeededNoise(seed);
    this.mode = "idle";
    this.previousMode = "idle";
    this.demoEpisodes = 0;
    this.currentDemoEpisodeSamples = 0;
    this.trainingUpdates = 0;
    this.learnerDiagnostics = { criticLoss: 0, actorLoss: 0, entropy: 0, alpha: 0.01 };
    this.interventions = 0;
    this.episodeInterventions = 0;
    this.episodeSuccessLatched = false;
    this.episodeMinDistance = Infinity;
    this.episodeIndex = 0;
    this.evalHistory = [];
    this.returnHistory = [];
    this.distanceHistory = [];
    this.interventionHistory = [];
    this.evalBatch = [];
    this.evalQueue = 0;
    this.evalReport.textContent = "";
    this.statusMessage = "all data cleared";
    this.resetEpisode();
  }

  finishDemoEpisode(message = "demonstration episode recorded") {
    if (this.currentDemoEpisodeSamples <= 0) return false;
    this.demoEpisodes += 1;
    this.currentDemoEpisodeSamples = 0;
    this.statusMessage = `${message} (${this.demoEpisodes})`;
    return true;
  }

  toggleDemonstration() {
    if (this.mode === "demonstration") {
      const saved = this.finishDemoEpisode("demonstration episode recorded");
      this.mode = "idle";
      if (!saved) this.statusMessage = "demonstration stopped";
      this.resetEpisode(this.mass.x);
      return;
    }
    this.learner.cancelTrainingQueue();
    this.mode = "demonstration";
    this.statusMessage = "collecting demonstration";
    this.resetEpisode(this.mass.x);
  }

  startTraining() {
    this.mode = "training";
    this.statusMessage = this.demoReplay.size > 0 ? "training with RLPD replay mix" : "training online-only until demonstration data exists";
    this.updateUi();
  }

  pauseTraining() {
    if (this.mode === "training") {
      this.learner.cancelTrainingQueue();
      this.mode = "idle";
      this.statusMessage = "training paused";
    }
    this.updateUi();
  }

  startEvaluation() {
    this.previousMode = this.mode === "training" ? "training" : "idle";
    this.learner.cancelTrainingQueue();
    this.mode = "evaluating";
    this.evalQueue = 3;
    this.evalBatch = [];
    this.statusMessage = "evaluating policy";
    this.resetEpisode();
  }

  observationForTcp(position, velocity = vec()) {
    return [
      position.x / RL_WORKSPACE_METERS,
      position.y / RL_WORKSPACE_METERS,
      clamp(velocity.x / RL_TWIST_SCALE, -2, 2),
      clamp(velocity.y / RL_TWIST_SCALE, -2, 2)
    ];
  }

  observation() {
    return this.observationForTcp(this.mass.x, this.mass.v);
  }

  deterministicPolicyAction(obs) {
    return this.learner.action(obs, 0).map((value) => clamp(value, -1, 1));
  }

  policyFieldAction(obs) {
    return this.learner.action(obs, 0).map((value) => clamp(value, -1, 1));
  }

  noisyPolicyAction(obs) {
    return this.learner.action(obs, this.params.explorationNoise).map((value) => clamp(value, -1, 1));
  }

  spaceMouseAction() {
    return [
      clamp(this.spaceMouseVector[0] ?? 0, -1, 1),
      clamp(this.spaceMouseVector[1] ?? 0, -1, 1)
    ];
  }

  isSpaceMouseActive() {
    const action = this.spaceMouseAction();
    return Math.abs(action[0]) > EPSILON || Math.abs(action[1]) > EPSILON;
  }

  inferAction(base, desired) {
    const scaleMeters = this.actionScale();
    return [
      clamp((desired.x - base.x) / scaleMeters, -1, 1),
      clamp((desired.y - base.y) / scaleMeters, -1, 1)
    ];
  }

  targetFromAction(base, action) {
    return this.constrainTcpTarget(base, vec(
      base.x + clamp(action[0] ?? 0, -1, 1) * this.actionScale(),
      base.y + clamp(action[1] ?? 0, -1, 1) * this.actionScale(),
      0
    ));
  }

  makePolicyReferenceCommand(target, base = this.mass.x) {
    return policyReferenceCommand(target, base, this.policyHz());
  }

  startPolicyStep() {
    const obs = this.observation();
    const base = { ...this.mass.x };
    let action = [0, 0];
    let source = "idle";
    let collect = false;
    let intervened = false;
    const spaceMouseActive = this.isSpaceMouseActive();
    const pointerActive = this.pointer.active;

    if (this.mode === "demonstration") {
      source = "demonstration";
      collect = spaceMouseActive || pointerActive;
      if (spaceMouseActive) {
        action = this.spaceMouseAction();
        intervened = true;
      } else if (pointerActive) {
        action = this.inferAction(base, vec(this.pointer.x, this.pointer.y, 0));
        intervened = true;
      }
    } else if (this.mode === "evaluating") {
      action = this.deterministicPolicyAction(obs);
      source = "policy";
      collect = true;
    } else if (this.mode === "training") {
      action = this.noisyPolicyAction(obs);
      source = "policy";
      collect = true;
      if (pointerActive) {
        action = this.inferAction(base, vec(this.pointer.x, this.pointer.y, 0));
        source = "kinesthetic";
        intervened = true;
      } else if (spaceMouseActive) {
        action = this.spaceMouseAction();
        source = "fake-spacemouse";
        intervened = true;
      }
    } else {
      if (pointerActive) {
        action = this.inferAction(base, vec(this.pointer.x, this.pointer.y, 0));
        source = "kinesthetic";
        intervened = true;
      } else if (spaceMouseActive) {
        action = this.spaceMouseAction();
        source = "fake-spacemouse";
        intervened = true;
      }
    }

    action = action.map((value) => clamp(value, -1, 1));
    this.currentAction = [...action];
    this.policyTarget = this.targetFromAction(base, action);
    this.lastExecutedDesiredPosition = { ...this.policyTarget };
    this.policyTargets.push(tracePoint(this.policyTarget, this.time));
    while (this.policyTargets.length > 180) this.policyTargets.shift();
    this.currentStep = {
      observation: obs,
      action,
      base,
      source,
      intervened,
      collect,
      startStep: this.episodeStep,
      overrideTarget: null
    };
    this.nextPolicyTime = this.time + this.policyPeriod();
  }

  markHumanOverride(source, target) {
    if (!this.currentStep || this.mode === "evaluating") return;
    this.lastExecutedDesiredPosition = { ...target };
    this.currentAction = this.inferAction(this.currentStep.base, target);
    if (this.mode === "demonstration") {
      this.currentStep.source = "demonstration";
      this.currentStep.intervened = true;
      this.currentStep.collect = true;
      this.currentStep.action = [...this.currentAction];
      this.currentStep.overrideTarget = { ...target };
      return;
    }
    this.currentStep.source = source;
    this.currentStep.intervened = true;
    this.currentStep.action = [...this.currentAction];
    this.currentStep.overrideTarget = { ...target };
  }

  finishPolicyStep() {
    if (!this.currentStep) return;
    const distanceToGoal = length(sub(this.goal(), this.mass.x));
    this.episodeMinDistance = Math.min(this.episodeMinDistance, distanceToGoal);
    const success = this.episodeSuccessLatched || distanceToGoal <= this.successThreshold();
    const reward = success ? 1 : 0;
    this.episodeStep += 1;
    this.episodeReturn += reward;
    const done = success || this.episodeStep >= this.params.episodeLength;
    const executedTarget = this.currentStep.overrideTarget || this.lastExecutedDesiredPosition;
    const humanControlled = this.currentStep.source === "kinesthetic"
      || this.currentStep.source === "demonstration"
      || this.currentStep.source === "fake-spacemouse";
    const action = humanControlled
      ? this.inferAction(this.currentStep.base, executedTarget)
      : this.currentStep.action;
    const transition = {
      observation: this.currentStep.observation,
      action: action.map((value) => clamp(value, -1, 1)),
      nextObservation: this.observation(),
      reward,
      done,
      mask: done ? 0 : 1,
      intervened: this.currentStep.intervened,
      source: this.currentStep.source
    };

    const storeDemoTransition = shouldStoreDemoTransition(this.mode, transition);
    if (this.mode === "demonstration") {
      if (storeDemoTransition) {
        this.demoReplay.push(transition);
        this.learner.pushTransition("demo", transition);
        this.currentDemoEpisodeSamples += 1;
      }
    } else if (this.mode === "training" && this.currentStep.collect) {
      this.onlineReplay.push(transition);
      this.learner.pushTransition("online", transition);
      if (storeDemoTransition) {
        this.demoReplay.push(transition);
        this.learner.pushTransition("demo", transition);
        this.interventions += 1;
        this.episodeInterventions += 1;
      }
    }

    this.previousAction = [...transition.action];
    if (this.mode === "training") this.runTrainingUpdates();
    if (done) this.completeEpisode(success, Math.min(distanceToGoal, this.episodeMinDistance));
  }

  completeEpisode(success, finalDistance) {
    const summary = {
      success,
      returnValue: this.episodeReturn,
      steps: this.episodeStep,
      finalDistance,
      interventions: this.episodeInterventions
    };
    this.returnHistory.push(this.episodeReturn);
    this.distanceHistory.push(finalDistance);
    this.interventionHistory.push(this.episodeInterventions / Math.max(1, this.episodeStep));
    for (const history of [this.returnHistory, this.distanceHistory, this.interventionHistory]) {
      while (history.length > 120) history.shift();
    }

    if (this.mode === "evaluating") {
      this.evalBatch.push(summary);
      this.evalHistory.push(summary.success ? 1 : 0);
      while (this.evalHistory.length > 40) this.evalHistory.shift();
      this.evalQueue -= 1;
      this.evalReport.innerHTML = `<strong>${success ? "Success" : "Failure"}</strong>: return ${formatNumber(summary.returnValue, 0)}, ${summary.steps} steps, final distance ${formatNumber(finalDistance, 3)} m.`;
      if (this.evalQueue <= 0) {
        const successes = this.evalBatch.filter((item) => item.success).length;
        const rate = successes / Math.max(1, this.evalBatch.length);
        const avgDistance = this.evalBatch.reduce((sum, item) => sum + item.finalDistance, 0) / Math.max(1, this.evalBatch.length);
        this.evalReport.innerHTML = `<strong>Evaluation complete</strong>: ${successes}/${this.evalBatch.length} successes, success rate ${formatNumber(rate * 100, 0)}%, average final distance ${formatNumber(avgDistance, 3)} m.`;
        this.mode = this.previousMode === "training" ? "training" : "idle";
        this.statusMessage = this.mode === "training" ? "training resumed" : "idle";
      }
    }

    if (this.mode === "demonstration") {
      this.finishDemoEpisode(success ? "demonstration episode reached goal" : "demonstration episode recorded");
      this.episodeIndex += 1;
      this.resetEpisode();
      return;
    }

    this.episodeIndex += 1;
    if (this.mode === "training" || this.mode === "idle" || this.mode === "evaluating") {
      this.resetEpisode();
    }
  }

  runTrainingUpdates() {
    const updates = clamp(Math.floor(Number(this.params.updatesPerStep) || 0), 0, 32);
    const trainingStarts = clamp(Math.floor(Number(this.params.trainingStarts) || 0), 0, 1000000);
    if (updates <= 0 || this.onlineReplay.size < trainingStarts || this.onlineReplay.size === 0) return;
    const batchSize = clamp(Math.floor(Number(this.params.batchSize) || RL_REACH_DEFAULTS.batchSize), 2, 512);
    const publishPeriod = Math.max(1, Math.floor(Number(this.params.policyPublishPeriod) || RL_REACH_DEFAULTS.policyPublishPeriod));
    this.learner.train({
      updates,
      batchSize,
      trainingStarts,
      discount: this.params.discount,
      publishPeriod
    });
  }

  highFrequencyTarget(dt) {
    let targetPose = { ...this.policyTarget };
    let target = this.makePolicyReferenceCommand(targetPose, this.currentStep?.base || this.mass.x);
    this.externalForce = vec();

    if (this.mode !== "evaluating" && this.pointer.active) {
      const cursor = vec(this.pointer.x, this.pointer.y, 0);
      const endEffectorToCursor = sub(cursor, this.mass.x);
      this.externalForce = vec(
        endEffectorToCursor.x * this.controlParams.forceGain,
        endEffectorToCursor.y * this.controlParams.forceGain,
        0
      );
      const guided = this.admittance.step(this.controlParams, this.measuredMass, this.externalForce, dt);
      targetPose = this.constrainTcpTarget(this.mass.x, vec(guided.x.x, guided.x.y, 0));
      target = {
        x: targetPose,
        v: { ...guided.v },
        a: { ...guided.a },
        jerk: guided.jerk ? { ...guided.jerk } : vec()
      };
      this.markHumanOverride("kinesthetic", targetPose);
    } else if (this.mode !== "evaluating" && this.isSpaceMouseActive()) {
      const base = this.currentStep?.base || this.mass.x;
      targetPose = this.targetFromAction(base, this.spaceMouseAction());
      target = this.makePolicyReferenceCommand(targetPose, base);
      this.markHumanOverride("fake-spacemouse", targetPose);
      this.admittance.reset(this.mass.x);
    } else {
      this.admittance.reset(this.mass.x);
    }

    this.lastExecutedDesiredPosition = { ...target.x };
    return target;
  }

  step(dt) {
    this.time += dt;
    if (this.time + EPSILON >= this.nextPolicyTime) {
      this.finishPolicyStep();
      if (!this.currentStep || this.time + EPSILON >= this.nextPolicyTime) {
        this.startPolicyStep();
      }
    }

    const target = this.highFrequencyTarget(dt);
    const ref = this.ref.step(target, this.controlParams, dt);
    ref.x = this.constrainTcpTarget(this.mass.x, vec(ref.x.x, ref.x.y, 0));
    this.ref.x = { ...ref.x };
    this.controllerTarget = cloneMotionState(ref);
    this.measuredMass = this.plant.measuredState();
    const dynamics = this.plant.dynamicsSnapshot(dt);
    const control = this.impedance.compute(this.controlParams, this.measuredMass, ref, dynamics, dt);
    const plantStep = this.plant.step(control.tauCommand, this.controlParams, dt);
    this.mass = plantStep.trueState;
    this.measuredMass = plantStep.measuredState;
    const distanceToGoal = length(sub(this.goal(), this.mass.x));
    this.episodeMinDistance = Math.min(this.episodeMinDistance, distanceToGoal);
    if (distanceToGoal <= this.successThreshold()) {
      this.episodeSuccessLatched = true;
      this.nextPolicyTime = Math.min(this.nextPolicyTime, this.time);
    }

    const traceStep = 0.003;
    const last = this.trajectory[this.trajectory.length - 1];
    if (!last || length(sub(this.mass.x, last)) > traceStep) {
      this.trajectory.push(tracePoint(this.mass.x, this.time));
      while (this.trajectory.length > 360) this.trajectory.shift();
    }
  }

  frame(timestamp) {
    this.resize();
    if (!this.lastTimestamp) this.lastTimestamp = timestamp;
    const elapsed = clamp((timestamp - this.lastTimestamp) / 1000, 0, 0.05);
    this.lastTimestamp = timestamp;
    this.accumulator += elapsed;
    const dt = 1 / CONTROL_HZ;
    while (this.accumulator >= dt) {
      this.step(dt);
      this.accumulator -= dt;
    }
    this.draw();
    this.drawLearningPlots();
    this.drawActionPlots();
    this.updateUi();
    requestAnimationFrame((next) => this.frame(next));
  }

  start() {
    requestAnimationFrame((time) => this.frame(time));
  }

  resize() {
    const dpr = Math.max(1, Math.min(window.devicePixelRatio || 1, 2));
    for (const canvas of [this.canvas, this.learningCanvas, this.actionCanvas]) {
      const rect = canvas.getBoundingClientRect();
      const width = Math.max(320, Math.floor(rect.width * dpr));
      const minHeight = canvas === this.actionCanvas ? 220 : 260;
      const height = Math.max(minHeight, Math.floor(rect.height * dpr));
      if (canvas.width !== width || canvas.height !== height) {
        canvas.width = width;
        canvas.height = height;
      }
    }
  }

  robotViewLayout(width = this.canvas.width, height = this.canvas.height) {
    return Simulation.prototype.robotViewLayout.call(this, width, height);
  }

  robotAbsoluteToScreen(position, layout = this.robotViewLayout()) {
    return Simulation.prototype.robotAbsoluteToScreen.call(this, position, layout);
  }

  robotLocalToScreen(position, layout = this.robotViewLayout()) {
    return Simulation.prototype.robotLocalToScreen.call(this, position, layout);
  }

  screenToRobotLocal(px, py, width, height) {
    return Simulation.prototype.screenToRobotLocal.call(this, px, py, width, height);
  }

  drawRobotGrid() {
    Simulation.prototype.drawRobotGrid.call(this);
  }

  drawRobotPolyline(points, color, width = 2, dash = []) {
    Simulation.prototype.drawRobotPolyline.call(this, points, color, width, dash);
  }

  drawRobotRing(position, radius, color) {
    Simulation.prototype.drawRobotRing.call(this, position, radius, color);
  }

  drawRobotDiamond(position, radius, fill) {
    Simulation.prototype.drawRobotDiamond.call(this, position, radius, fill);
  }

  drawRobotArrowBetween(from, to, color) {
    Simulation.prototype.drawRobotArrowBetween.call(this, from, to, color);
  }

  drawRobotVectorArrow(from, vector, color, gain = 0.001) {
    Simulation.prototype.drawRobotVectorArrow.call(this, from, vector, color, gain);
  }

  drawRobotLink(start, end, widthStart, widthEnd, dpr) {
    Simulation.prototype.drawRobotLink.call(this, start, end, widthStart, widthEnd, dpr);
  }

  drawRobotJoint(point, radius, variant, dpr) {
    Simulation.prototype.drawRobotJoint.call(this, point, radius, variant, dpr);
  }

  drawRobotGripper(end, angle, dpr) {
    Simulation.prototype.drawRobotGripper.call(this, end, angle, dpr);
  }

  drawPlanarArm() {
    Simulation.prototype.drawPlanarArm.call(this);
  }

  drawObstacle(layout) {
    const ctx = this.ctx;
    const dpr = Math.max(1, Math.min(window.devicePixelRatio || 1, 2));
    const rect = this.obstacleRect(false);
    const topLeft = this.robotLocalToScreen(vec(rect.minX, rect.maxY, 0), layout);
    const bottomRight = this.robotLocalToScreen(vec(rect.maxX, rect.minY, 0), layout);
    const width = bottomRight.x - topLeft.x;
    const height = bottomRight.y - topLeft.y;

    ctx.save();
    ctx.fillStyle = "rgba(227, 107, 44, 0.20)";
    ctx.strokeStyle = "rgba(227, 107, 44, 0.92)";
    ctx.lineWidth = 2 * dpr;
    ctx.fillRect(topLeft.x, topLeft.y, width, height);
    ctx.strokeRect(topLeft.x, topLeft.y, width, height);

    const marginRect = this.obstacleRect(true);
    const marginTopLeft = this.robotLocalToScreen(vec(marginRect.minX, marginRect.maxY, 0), layout);
    const marginBottomRight = this.robotLocalToScreen(vec(marginRect.maxX, marginRect.minY, 0), layout);
    ctx.setLineDash([6 * dpr, 5 * dpr]);
    ctx.strokeStyle = "rgba(227, 107, 44, 0.48)";
    ctx.lineWidth = 1.2 * dpr;
    ctx.strokeRect(
      marginTopLeft.x,
      marginTopLeft.y,
      marginBottomRight.x - marginTopLeft.x,
      marginBottomRight.y - marginTopLeft.y
    );
    ctx.restore();
  }

  policyFieldGeometryKey(layout) {
    const rect = this.obstacleRect(true);
    return [
      POLICY_FIELD_GRID,
      layout.reach,
      this.plant.home.x,
      this.plant.home.y,
      rect.minX,
      rect.maxX,
      rect.minY,
      rect.maxY
    ].map((value) => Number(value).toFixed(5)).join("|");
  }

  createPolicyFieldCache(layout, snapshot, key) {
    const workspaceRadius = layout.reach;
    const spacing = (workspaceRadius * 2) / Math.max(1, POLICY_FIELD_GRID - 1);
    const items = [];
    for (let row = 0; row < POLICY_FIELD_GRID; row += 1) {
      for (let col = 0; col < POLICY_FIELD_GRID; col += 1) {
        const point = vec(
          -workspaceRadius - this.plant.home.x + col * spacing,
          -workspaceRadius - this.plant.home.y + row * spacing,
          0
        );
        if (!this.plant.isPositionReachable(point, POLICY_FIELD_REACH_TOLERANCE)) continue;
        const obstacle = this.isInsideObstacle(point);
        items.push({
          point,
          obstacle,
          observation: obstacle ? null : this.observationForTcp(point, vec()),
          action: null
        });
      }
    }
    return {
      key,
      snapshot,
      items,
      nextIndex: 0,
      complete: items.length === 0
    };
  }

  refreshPolicyFieldCache(cache, batchSize) {
    if (!cache || cache.complete) return;
    let evaluated = 0;
    while (cache.nextIndex < cache.items.length && evaluated < batchSize) {
      const item = cache.items[cache.nextIndex];
      if (!item.obstacle && !item.action) {
        item.action = rlActorSnapshotAction(cache.snapshot, item.observation, null, 0);
      }
      cache.nextIndex += 1;
      evaluated += 1;
    }
    cache.complete = cache.nextIndex >= cache.items.length;
  }

  policyFieldDrawCache(layout) {
    const snapshot = this.learner.snapshot;
    const key = this.policyFieldGeometryKey(layout);
    const activeMatches = this.policyFieldCache
      && this.policyFieldCache.key === key
      && this.policyFieldCache.snapshot === snapshot;

    if (!activeMatches) {
      this.policyFieldCache = this.createPolicyFieldCache(layout, snapshot, key);
    }

    const batchSize = this.learner.isTrainingActive()
      ? POLICY_FIELD_TRAINING_EVAL_BATCH
      : POLICY_FIELD_IDLE_EVAL_BATCH;
    this.refreshPolicyFieldCache(this.policyFieldCache, batchSize);
    return this.policyFieldCache;
  }

  drawPolicyFieldOverlay(layout) {
    if (!this.showPolicyField) return;
    const cache = this.policyFieldDrawCache(layout);
    if (!cache) return;
    const ctx = this.ctx;
    const dpr = Math.max(1, Math.min(window.devicePixelRatio || 1, 2));
    const workspaceRadius = layout.reach;
    const spacing = (workspaceRadius * 2) / Math.max(1, POLICY_FIELD_GRID - 1);
    const gridSpacingPx = spacing * layout.scalePx;
    const maxArrowPx = Math.min(
      POLICY_FIELD_MAX_ARROW_PX * dpr,
      Math.max(POLICY_FIELD_MIN_ARROW_PX * dpr, gridSpacingPx * POLICY_FIELD_ARROW_GRID_RATIO)
    );
    const dotRadius = Math.min(3.5 * dpr, Math.max(2.2 * dpr, maxArrowPx * 0.18));

    ctx.save();
    ctx.lineWidth = 1.25 * dpr;
    ctx.strokeStyle = "rgba(143, 107, 255, 0.42)";
    ctx.fillStyle = "rgba(143, 107, 255, 0.42)";

    for (const item of cache.items) {
      const point = item.point;
      const start = this.robotLocalToScreen(point, layout);
      if (item.obstacle) {
        ctx.globalAlpha = 0.34;
        ctx.fillStyle = "rgba(227, 107, 44, 0.58)";
        ctx.beginPath();
        ctx.arc(start.x, start.y, dotRadius * 0.9, 0, TWO_PI);
        ctx.fill();
        ctx.fillStyle = "rgba(143, 107, 255, 0.42)";
        continue;
      }

      const action = item.action;
      if (!action) {
        ctx.globalAlpha = 0.12;
        ctx.beginPath();
        ctx.arc(start.x, start.y, dotRadius, 0, TWO_PI);
        ctx.fill();
        continue;
      }

      const magnitude = Math.hypot(action[0] ?? 0, action[1] ?? 0);
      if (magnitude <= POLICY_FIELD_DOT_EPSILON) {
        ctx.globalAlpha = 0.28;
        ctx.beginPath();
        ctx.arc(start.x, start.y, dotRadius, 0, TWO_PI);
        ctx.fill();
        continue;
      }

      const visualMagnitude = clamp(magnitude / POLICY_FIELD_MAX_ACTION_MAGNITUDE, 0, 1);
      const visualLength = visualMagnitude * maxArrowPx;
      const end = {
        x: start.x + ((action[0] ?? 0) / magnitude) * visualLength,
        y: start.y - ((action[1] ?? 0) / magnitude) * visualLength
      };
      const angle = Math.atan2(end.y - start.y, end.x - start.x);
      const head = Math.min(5.5 * dpr, Math.max(2.5 * dpr, visualLength * 0.35));

      ctx.globalAlpha = clamp(0.22 + visualMagnitude * 0.42, 0.22, 0.64);
      ctx.beginPath();
      ctx.moveTo(start.x, start.y);
      ctx.lineTo(end.x, end.y);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(end.x, end.y);
      ctx.lineTo(end.x - Math.cos(angle - 0.55) * head, end.y - Math.sin(angle - 0.55) * head);
      ctx.lineTo(end.x - Math.cos(angle + 0.55) * head, end.y - Math.sin(angle + 0.55) * head);
      ctx.closePath();
      ctx.fill();
    }

    ctx.restore();
  }

  draw() {
    const ctx = this.ctx;
    const dpr = Math.max(1, Math.min(window.devicePixelRatio || 1, 2));
    const goal = this.goal();
    const layout = this.robotViewLayout();
    this.drawRobotGrid();
    this.drawRobotPolyline(this.trajectory, "rgba(255,255,255,0.48)", 3);
    this.drawRobotPolyline(this.policyTargets, "rgba(255, 209, 102, 0.50)", 2, [8, 7]);
    this.drawObstacle(layout);

    const goalScreen = this.robotLocalToScreen(goal, layout);
    ctx.save();
    ctx.beginPath();
    ctx.arc(goalScreen.x, goalScreen.y, this.successThreshold() * layout.scalePx, 0, TWO_PI);
    ctx.fillStyle = "rgba(0, 168, 118, 0.18)";
    ctx.fill();
    ctx.lineWidth = 2.5 * dpr;
    ctx.strokeStyle = "rgba(0, 168, 118, 0.88)";
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(goalScreen.x - 12 * dpr, goalScreen.y);
    ctx.lineTo(goalScreen.x + 12 * dpr, goalScreen.y);
    ctx.moveTo(goalScreen.x, goalScreen.y - 12 * dpr);
    ctx.lineTo(goalScreen.x, goalScreen.y + 12 * dpr);
    ctx.stroke();
    ctx.restore();

    this.drawPolicyFieldOverlay(layout);
    this.drawPlanarArm();
    this.drawRobotRing(this.controllerTarget.x, 12, COLORS.reference);
    this.drawRobotDiamond(this.policyTarget, 9, COLORS.command);
    if (this.pointer.active && this.mode !== "evaluating") {
      this.drawRobotVectorArrow(this.mass.x, this.externalForce, COLORS.external, 1 / Math.max(EPSILON, this.controlParams.forceGain));
    }

    ctx.save();
    ctx.fillStyle = "rgba(255,255,255,0.82)";
    ctx.font = `${12 * dpr}px ui-sans-serif, system-ui`;
    ctx.textBaseline = "middle";
    const rows = [
      [COLORS.command, "policy target"],
      [COLORS.reference, "controller target"]
    ];
    let y = 24 * dpr;
    for (const [color, label] of rows) {
      ctx.fillStyle = color;
      ctx.fillRect(20 * dpr, y - 4 * dpr, 18 * dpr, 4 * dpr);
      ctx.fillStyle = "rgba(255,255,255,0.82)";
      ctx.fillText(label, 48 * dpr, y - 2 * dpr);
      y += 20 * dpr;
    }
    ctx.restore();
  }

  drawSeriesPanel(ctx, rect, values, label, color, yMin, yMax, yLabel) {
    const dpr = Math.max(1, Math.min(window.devicePixelRatio || 1, 2));
    ctx.strokeStyle = COLORS.grid;
    ctx.lineWidth = 1;
    for (let i = 0; i <= 4; i += 1) {
      const x = rect.x + (i / 4) * rect.w;
      ctx.beginPath();
      ctx.moveTo(x, rect.y);
      ctx.lineTo(x, rect.y + rect.h);
      ctx.stroke();
    }
    for (let i = 0; i <= 3; i += 1) {
      const y = rect.y + (i / 3) * rect.h;
      ctx.beginPath();
      ctx.moveTo(rect.x, y);
      ctx.lineTo(rect.x + rect.w, y);
      ctx.stroke();
    }
    ctx.fillStyle = "rgba(255,255,255,0.78)";
    ctx.font = `${12 * dpr}px ui-sans-serif, system-ui`;
    ctx.textBaseline = "top";
    ctx.fillText(label, rect.x, rect.y - 20 * dpr);
    ctx.save();
    ctx.translate(rect.x - 30 * dpr, rect.y + rect.h * 0.5);
    ctx.rotate(-Math.PI / 2);
    ctx.fillStyle = "rgba(255,255,255,0.62)";
    ctx.textAlign = "center";
    ctx.fillText(yLabel, 0, 0);
    ctx.restore();
    ctx.textAlign = "right";
    ctx.fillStyle = "rgba(255,255,255,0.52)";
    ctx.fillText(formatNumber(yMax, yMax <= 1 ? 2 : 3), rect.x - 6 * dpr, rect.y - 4 * dpr);
    ctx.fillText(formatNumber(yMin, yMax <= 1 ? 2 : 3), rect.x - 6 * dpr, rect.y + rect.h - 10 * dpr);
    ctx.textAlign = "left";
    if (values.length === 0) return;

    const clipped = values.slice(-80);
    const xForIndex = (index) => rect.x + (index / Math.max(1, clipped.length - 1)) * rect.w;
    const yForValue = (value) => rect.y + (1 - (value - yMin) / Math.max(EPSILON, yMax - yMin)) * rect.h;
    if (clipped.length === 1) {
      ctx.fillStyle = color;
      ctx.beginPath();
      ctx.arc(xForIndex(0), yForValue(clamp(clipped[0], yMin, yMax)), 3.5 * dpr, 0, TWO_PI);
      ctx.fill();
      return;
    }
    ctx.save();
    ctx.beginPath();
    ctx.rect(rect.x, rect.y, rect.w, rect.h);
    ctx.clip();
    ctx.strokeStyle = color;
    ctx.lineWidth = 2.5 * dpr;
    ctx.beginPath();
    clipped.forEach((value, index) => {
      const x = xForIndex(index);
      const y = yForValue(clamp(value, yMin, yMax));
      if (index === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();
    ctx.restore();
  }

  drawLearningPlots() {
    const ctx = this.learningCtx;
    const width = this.learningCanvas.width;
    const height = this.learningCanvas.height;
    const dpr = Math.max(1, Math.min(window.devicePixelRatio || 1, 2));
    ctx.fillStyle = "#101820";
    ctx.fillRect(0, 0, width, height);
    const padLeft = 54 * dpr;
    const padRight = 18 * dpr;
    const topPad = 42 * dpr;
    const bottomPad = 32 * dpr;
    const gap = 28 * dpr;
    const panelW = (width - padLeft - padRight - gap * 2) / 3;
    const panelH = height - topPad - bottomPad;
    const currentDistance = length(sub(this.goal(), this.mass.x));
    const currentInterventionRate = this.episodeInterventions / Math.max(1, this.episodeStep);
    const rewardValues = [...this.returnHistory, this.episodeReturn > 0 ? 1 : 0];
    const distanceValues = [...this.distanceHistory, currentDistance];
    const interventionRateValues = [...this.interventionHistory, currentInterventionRate];
    const maxDistance = Math.max(0.05, ...distanceValues.slice(-80), this.successThreshold() * 2);
    const panels = [
      { values: rewardValues, label: "reward", yLabel: "reward", color: COLORS.command, min: 0, max: 1, x: padLeft, y: topPad },
      { values: distanceValues, label: "final distance to goal", yLabel: "distance (m)", color: COLORS.reference, min: 0, max: maxDistance, x: padLeft + panelW + gap, y: topPad },
      { values: interventionRateValues, label: "intervention rate", yLabel: "rate", color: COLORS.external, min: 0, max: 1, x: padLeft + (panelW + gap) * 2, y: topPad }
    ];
    for (const panel of panels) {
      this.drawSeriesPanel(ctx, { x: panel.x, y: panel.y, w: panelW, h: panelH }, panel.values, panel.label, panel.color, panel.min, panel.max, panel.yLabel);
    }
  }

  userActionSamples() {
    return this.demoReplay.items
      .filter((transition) => (
        transition.source === "demonstration"
        || transition.source === "kinesthetic"
        || transition.source === "fake-spacemouse"
      ))
      .slice(-220);
  }

  actionSampleColor(sample) {
    if (sample.source === "kinesthetic") return COLORS.external;
    if (sample.source === "fake-spacemouse") return COLORS.force;
    return COLORS.command;
  }

  drawActionPanel(ctx, rect, samples, axis, label, yLabel) {
    const dpr = Math.max(1, Math.min(window.devicePixelRatio || 1, 2));
    ctx.strokeStyle = COLORS.grid;
    ctx.lineWidth = 1;
    for (let i = 0; i <= 4; i += 1) {
      const x = rect.x + (i / 4) * rect.w;
      ctx.beginPath();
      ctx.moveTo(x, rect.y);
      ctx.lineTo(x, rect.y + rect.h);
      ctx.stroke();
    }
    for (let i = 0; i <= 4; i += 1) {
      const y = rect.y + (i / 4) * rect.h;
      ctx.beginPath();
      ctx.moveTo(rect.x, y);
      ctx.lineTo(rect.x + rect.w, y);
      ctx.stroke();
    }

    const zeroY = rect.y + rect.h * 0.5;
    ctx.strokeStyle = "rgba(255,255,255,0.22)";
    ctx.lineWidth = 1.5 * dpr;
    ctx.beginPath();
    ctx.moveTo(rect.x, zeroY);
    ctx.lineTo(rect.x + rect.w, zeroY);
    ctx.stroke();

    ctx.fillStyle = "rgba(255,255,255,0.78)";
    ctx.font = `${12 * dpr}px ui-sans-serif, system-ui`;
    ctx.textBaseline = "top";
    ctx.fillText(label, rect.x, rect.y - 18 * dpr);
    ctx.save();
    ctx.translate(rect.x - 30 * dpr, rect.y + rect.h * 0.5);
    ctx.rotate(-Math.PI / 2);
    ctx.fillStyle = "rgba(255,255,255,0.62)";
    ctx.textAlign = "center";
    ctx.fillText(yLabel, 0, 0);
    ctx.restore();
    ctx.fillStyle = "rgba(255,255,255,0.52)";
    ctx.textAlign = "right";
    ctx.fillText("+1", rect.x + rect.w, rect.y - 2 * dpr);
    ctx.fillText("0", rect.x + rect.w, zeroY - 6 * dpr);
    ctx.fillText("-1", rect.x + rect.w, rect.y + rect.h - 12 * dpr);
    ctx.textAlign = "left";
    if (samples.length === 0) return;

    const xForIndex = (index) => rect.x + (index / Math.max(1, samples.length - 1)) * rect.w;
    const yForValue = (value) => rect.y + (1 - ((clamp(value, -1, 1) + 1) / 2)) * rect.h;

    ctx.save();
    ctx.beginPath();
    ctx.rect(rect.x, rect.y, rect.w, rect.h);
    ctx.clip();
    if (samples.length === 1) {
      const sample = samples[0];
      ctx.fillStyle = this.actionSampleColor(sample);
      ctx.beginPath();
      ctx.arc(xForIndex(0), yForValue(sample.action[axis] ?? 0), 3.5 * dpr, 0, TWO_PI);
      ctx.fill();
    } else {
      for (let i = 1; i < samples.length; i += 1) {
        const previous = samples[i - 1];
        const current = samples[i];
        ctx.strokeStyle = this.actionSampleColor(current);
        ctx.lineWidth = 2.2 * dpr;
        ctx.beginPath();
        ctx.moveTo(xForIndex(i - 1), yForValue(previous.action[axis] ?? 0));
        ctx.lineTo(xForIndex(i), yForValue(current.action[axis] ?? 0));
        ctx.stroke();
      }
    }
    ctx.restore();
  }

  drawActionPlots() {
    const ctx = this.actionCtx;
    const width = this.actionCanvas.width;
    const height = this.actionCanvas.height;
    const dpr = Math.max(1, Math.min(window.devicePixelRatio || 1, 2));
    ctx.fillStyle = "#101820";
    ctx.fillRect(0, 0, width, height);

    const padLeft = 54 * dpr;
    const padRight = 18 * dpr;
    const topPad = 34 * dpr;
    const bottomPad = 24 * dpr;
    const gap = 32 * dpr;
    const panelW = (width - padLeft - padRight - gap) / 2;
    const panelH = height - topPad - bottomPad;
    const samples = this.userActionSamples();
    this.drawActionPanel(ctx, { x: padLeft, y: topPad, w: panelW, h: panelH }, samples, 0, "user action x", "action x");
    this.drawActionPanel(ctx, { x: padLeft + panelW + gap, y: topPad, w: panelW, h: panelH }, samples, 1, "user action y", "action y");

    const legendY = height - 14 * dpr;
    const legend = [
      [COLORS.command, "demo"],
      [COLORS.external, "drag"],
      [COLORS.force, "joystick"]
    ];
    let x = padLeft;
    ctx.font = `${11 * dpr}px ui-sans-serif, system-ui`;
    ctx.textBaseline = "middle";
    for (const [color, text] of legend) {
      ctx.fillStyle = color;
      ctx.fillRect(x, legendY - 3 * dpr, 14 * dpr, 3 * dpr);
      ctx.fillStyle = "rgba(255,255,255,0.70)";
      ctx.fillText(text, x + 20 * dpr, legendY - 2 * dpr);
      x += 74 * dpr;
    }
  }

  recentEvalSuccessRate() {
    const window = this.evalHistory.slice(-10);
    if (window.length === 0) return null;
    return window.reduce((sum, value) => sum + value, 0) / window.length;
  }

  updateUi() {
    const modeLabels = {
      idle: "idle",
      demonstration: "collecting demonstration",
      training: "training",
      evaluating: "evaluating"
    };
    const interventionActive = this.mode !== "evaluating" && (this.pointer.active || this.isSpaceMouseActive());
    this.stateEls.mode.textContent = modeLabels[this.mode];
    this.stateEls.mode.dataset.active = this.mode !== "idle" ? "true" : "false";
    this.stateEls.intervention.textContent = interventionActive ? "intervention active" : this.mode === "evaluating" ? "interventions disabled" : "intervention inactive";
    this.stateEls.intervention.dataset.active = interventionActive ? "true" : "false";
    this.stateEls.intervention.dataset.warn = this.mode === "evaluating" ? "true" : "false";
    const trainingStarts = clamp(Math.floor(Number(this.params.trainingStarts) || 0), 0, 1000000);
    if (this.learnerWorkerError) {
      this.stateEls.mixture.textContent = `learner unavailable: ${this.learnerWorkerError}`;
      this.stateEls.mixture.dataset.warn = "true";
    } else if (this.mode === "training") {
      if (this.onlineReplay.size < trainingStarts) {
        this.stateEls.mixture.textContent = `filling online replay ${this.onlineReplay.size}/${trainingStarts}`;
        this.stateEls.mixture.dataset.warn = "true";
      } else {
        this.stateEls.mixture.textContent = this.demoReplay.size > 0
          ? "training mix 50/50 online+demo"
          : "training online-only updates";
        this.stateEls.mixture.dataset.warn = this.demoReplay.size > 0 ? "false" : "true";
      }
    } else if (this.mode === "demonstration") {
      this.stateEls.mixture.textContent = `recording demonstration ${this.demoEpisodes + 1}`;
      this.stateEls.mixture.dataset.warn = "false";
    } else if (this.mode === "evaluating") {
      this.stateEls.mixture.textContent = "evaluation rollout";
      this.stateEls.mixture.dataset.warn = "false";
    } else {
      this.stateEls.mixture.textContent = this.demoReplay.size > 0
        ? `${this.demoEpisodes} demonstrations ready`
        : "waiting for demonstration";
      this.stateEls.mixture.dataset.warn = "false";
    }

    const evalRate = this.recentEvalSuccessRate();
    const values = [
      ["episode step", `${this.episodeStep}/${Math.floor(this.params.episodeLength)}`],
      ["eval success", evalRate === null ? "n/a" : `${formatNumber(evalRate * 100, 0)}%`],
      ["online replay", String(this.onlineReplay.size)],
      ["demonstrations", String(this.demoEpisodes)],
      ["interventions", String(this.interventions)],
      ["training updates", String(this.trainingUpdates)]
    ];
    this.readout.innerHTML = values
      .map(([label, value]) => `<div><span>${label}</span><strong>${value}</strong></div>`)
      .join("");

    this.actionButtons["Provide demonstration"].textContent = this.mode === "demonstration" ? "Stop demonstration" : "Provide demonstration";
    this.actionButtons["Start training"].disabled = this.mode === "training" || this.mode === "evaluating";
    this.actionButtons["Pause training"].disabled = this.mode !== "training";
    this.actionButtons["Evaluate policy"].disabled = this.mode === "evaluating";
    if (this.joystick) this.joystick.dataset.disabled = this.mode === "evaluating" ? "true" : "false";
    if (this.mode === "evaluating") {
      this.spaceMouseVector = [0, 0];
      this.spaceMouseDragging = false;
      if (this.joystick) this.joystick.dataset.active = "false";
      if (this.joystickKnob) this.joystickKnob.style.transform = "translate(-50%, -50%)";
    }
  }
}

function varColor(name, fallback) {
  const value = getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  return value || fallback;
}

function startRLReachDemo() {
  const canvas = document.getElementById("rl-reach-canvas");
  const learningCanvas = document.getElementById("rl-learning-canvas");
  const actionCanvas = document.getElementById("rl-action-canvas");
  const readout = document.getElementById("rl-readout");
  const controls = document.getElementById("rl-controls");
  const runControls = document.getElementById("rl-run-controls");
  const evalReport = document.getElementById("rl-eval-report");
  const spacemouse = document.getElementById("rl-spacemouse");
  if (!canvas || !learningCanvas || !actionCanvas || !readout || !controls || !runControls || !evalReport || !spacemouse) return null;
  const stateEls = {
    mode: document.querySelector("[data-rl-state='mode']"),
    mixture: document.querySelector("[data-rl-state='mixture']"),
    intervention: document.querySelector("[data-rl-state='intervention']")
  };
  const demo = new RLReachDemo(canvas, learningCanvas, actionCanvas, readout, controls, runControls, evalReport, stateEls, spacemouse);
  demo.start();
  return demo;
}

function startHero() {
  const canvas = document.getElementById("hero-canvas");
  const ctx = canvas.getContext("2d");
  const points = Array.from({ length: 58 }, (_, i) => ({
    phase: (i / 58) * TWO_PI,
    lane: (i % 9) / 8,
    radius: 2 + (i % 4)
  }));

  function resize() {
    const dpr = Math.max(1, Math.min(window.devicePixelRatio || 1, 2));
    const rect = canvas.getBoundingClientRect();
    canvas.width = Math.max(320, Math.floor(rect.width * dpr));
    canvas.height = Math.max(320, Math.floor(rect.height * dpr));
  }

  function draw(time) {
    resize();
    const t = time / 1000;
    const width = canvas.width;
    const height = canvas.height;
    ctx.clearRect(0, 0, width, height);
    ctx.fillStyle = "#0b1117";
    ctx.fillRect(0, 0, width, height);

    const centerX = width * 0.68;
    const centerY = height * 0.48;
    const scaleX = width * 0.20;
    const scaleY = height * 0.28;

    ctx.strokeStyle = "rgba(0,168,118,0.26)";
    ctx.lineWidth = 2;
    ctx.beginPath();
    for (let i = 0; i <= 360; i++) {
      const a = (i / 360) * TWO_PI;
      const x = centerX + Math.cos(a) * scaleX;
      const y = centerY + Math.sin(a * 2) * scaleY * 0.46;
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    ctx.stroke();

    for (const point of points) {
      const phase = point.phase + t * (0.28 + point.lane * 0.12);
      const x = centerX + Math.cos(phase) * scaleX * (0.42 + point.lane * 0.7);
      const y = centerY + Math.sin(phase * 1.7) * scaleY * (0.25 + point.lane * 0.58);
      ctx.fillStyle = point.lane > 0.58 ? "rgba(49,91,220,0.55)" : "rgba(0,168,118,0.62)";
      ctx.beginPath();
      ctx.arc(x, y, point.radius * Math.max(1, Math.min(window.devicePixelRatio || 1, 2)), 0, TWO_PI);
      ctx.fill();
    }

    const refX = centerX + Math.cos(t * 1.15) * scaleX * 0.75;
    const refY = centerY + Math.sin(t * 1.15) * scaleY * 0.44;
    const massX = centerX + Math.cos(t * 1.15 - 0.42) * scaleX * 0.70;
    const massY = centerY + Math.sin(t * 1.15 - 0.42) * scaleY * 0.40;
    ctx.strokeStyle = "rgba(255,255,255,0.64)";
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(massX, massY);
    ctx.lineTo(refX, refY);
    ctx.stroke();
    ctx.fillStyle = "#00a876";
    ctx.beginPath();
    ctx.arc(refX, refY, 9, 0, TWO_PI);
    ctx.fill();
    ctx.fillStyle = "#ffffff";
    ctx.beginPath();
    ctx.arc(massX, massY, 16, 0, TWO_PI);
    ctx.fill();

    requestAnimationFrame(draw);
  }

  requestAnimationFrame(draw);
}

function startSignalFlow() {
  const canvases = {
    policy: document.getElementById("policy-input-canvas"),
    external: document.getElementById("external-force-canvas"),
    ref: document.getElementById("reference-output-canvas"),
    mass: document.getElementById("mass-output-canvas")
  };
  if (!Object.values(canvases).every(Boolean)) return;

  const controls = Array.from(document.querySelectorAll("[data-signal-param]"));
  const valueDisplays = Array.from(document.querySelectorAll("[data-signal-value]"));
  const modeToggle = document.querySelector("[data-signal-mode-toggle]");
  const modeLabel = document.querySelector("[data-signal-mode-label]");
  const signalChain = document.querySelector(".signal-chain");
  const params = {
    inputMode: "policy",
    amplitude: 0.16,
    signalHz: 0.45,
    policyHz: DEFAULT_POLICY_HZ,
    forceAmplitude: 12,
    forceHz: 0.45,
    admittanceMass: DEFAULTS.admittanceMass,
    admittanceDamping: DEFAULTS.admittanceDamping,
    admittanceStiffness: DEFAULTS.admittanceStiffness,
    bandwidth: 30,
    velocityLimit: 0.22,
    accelerationLimit: 2,
    jerkLimit: 10000,
    cartesianMass: 1,
    stiffness: 750,
    dampingFactor: 0.7,
    maxJointTorque: DEFAULTS.maxJointTorque,
    sensorCutoff: DEFAULTS.sensorCutoff,
    windowSeconds: 6
  };
  const refGenerator = new ReferenceGenerator();
  const admittance = new AdmittanceController();
  const controller = new CartesianImpedanceController();
  const plant = new ThreeDofRobotPlant(DEFAULTS);
  const state = {
    time: 0,
    accumulator: 0,
    lastTimestamp: 0,
    nextPolicyUpdate: 0,
    lastTraceTime: -Infinity,
    policy: { x: vec(), v: vec(), a: vec(), jerk: vec() },
    admittanceTarget: { x: vec(), v: vec(), a: vec(), jerk: vec() },
    ref: { x: vec(), v: vec(), a: vec(), jerk: vec() },
    mass: { x: vec(), v: vec(), a: vec() },
    externalForce: vec(),
    force: vec(),
    appliedWrench: vec(),
    torque: [0, 0, 0],
    appliedTorque: [0, 0, 0],
    trace: [],
    policySamples: [],
    forceSamples: []
  };

  const displayUnits = {
    amplitude: "m",
    signalHz: "Hz",
    policyHz: "Hz",
    forceAmplitude: "N",
    forceHz: "Hz",
    admittanceMass: "kg",
    admittanceDamping: "N s/m",
    admittanceStiffness: "N/m",
    bandwidth: "1/s",
    velocityLimit: "m/s",
    accelerationLimit: "m/s^2",
    jerkLimit: "m/s^3",
    cartesianMass: "x",
    stiffness: "N/m",
    dampingFactor: "",
    maxJointTorque: "N m",
    sensorCutoff: "Hz"
  };

  const displayDigits = {
    amplitude: 3,
    signalHz: 2,
    policyHz: 0,
    forceAmplitude: 0,
    forceHz: 2,
    admittanceMass: 1,
    admittanceDamping: 0,
    admittanceStiffness: 0,
    bandwidth: 1,
    velocityLimit: 3,
    accelerationLimit: 2,
    jerkLimit: 0,
    cartesianMass: 1,
    stiffness: 0,
    dampingFactor: 2,
    maxJointTorque: 0,
    sensorCutoff: 0
  };

  controls.forEach((input) => {
    const key = input.dataset.signalParam;
    if (key in params) params[key] = Number(input.value);
    input.addEventListener("input", () => {
      params[key] = Number(input.value);
      reset();
      updateValueDisplays();
    });
  });

  if (modeToggle) {
    modeToggle.addEventListener("click", () => {
      params.inputMode = params.inputMode === "policy" ? "external" : "policy";
      reset();
      updateValueDisplays();
      updateModeDisplay();
    });
  }

  function signalValueText(key) {
    const unit = displayUnits[key];
    const digits = displayDigits[key] ?? 2;
    const value = formatNumber(params[key], digits);
    return unit ? `${value} ${unit}` : value;
  }

  function updateValueDisplays() {
    valueDisplays.forEach((display) => {
      const key = display.dataset.signalValue;
      if (key in params) display.textContent = signalValueText(key);
    });
  }

  function updateModeDisplay() {
    if (!modeToggle) return;
    const externalMode = params.inputMode === "external";
    modeToggle.setAttribute("aria-pressed", String(externalMode));
    modeToggle.dataset.mode = params.inputMode;
    if (signalChain) signalChain.dataset.inputMode = params.inputMode;
    if (modeLabel) modeLabel.textContent = externalMode ? "External force" : "Policy";
  }

  function reset() {
    state.time = 0;
    state.accumulator = 0;
    state.lastTimestamp = 0;
    state.nextPolicyUpdate = 0;
    state.lastTraceTime = -Infinity;
    state.policy = { x: vec(), v: vec(), a: vec(), jerk: vec() };
    state.admittanceTarget = { x: vec(), v: vec(), a: vec(), jerk: vec() };
    state.ref = { x: vec(), v: vec(), a: vec(), jerk: vec() };
    state.externalForce = vec();
    state.force = vec();
    state.appliedWrench = vec();
    state.torque = [0, 0, 0];
    state.appliedTorque = [0, 0, 0];
    state.trace = [];
    state.policySamples = [];
    state.forceSamples = [];
    plant.resetWithParams(flowParams(), vec());
    state.mass = plant.trueState();
    refGenerator.reset(state.mass.x);
    admittance.reset(state.mass.x);
    controller.reset();
  }

  function resize(canvas) {
    const dpr = Math.max(1, Math.min(window.devicePixelRatio || 1, 2));
    const rect = canvas.getBoundingClientRect();
    const width = Math.max(220, Math.floor(rect.width * dpr));
    const height = Math.max(150, Math.floor(rect.height * dpr));
    if (canvas.width !== width || canvas.height !== height) {
      canvas.width = width;
      canvas.height = height;
    }
    return dpr;
  }

  function desiredPolicy(time) {
    return vec(0, params.amplitude * Math.sin(TWO_PI * params.signalHz * time), 0);
  }

  function desiredExternalForce(time) {
    return vec(0, params.forceAmplitude * Math.sin(TWO_PI * params.forceHz * time), 0);
  }

  function flowParams() {
    return {
      ...DEFAULTS,
      stack: "C1",
      mass: params.cartesianMass,
      stiffness: params.stiffness,
      dampingFactor: params.dampingFactor,
      admittanceMass: params.admittanceMass,
      admittanceDamping: params.admittanceDamping,
      admittanceStiffness: params.admittanceStiffness,
      bandwidth: params.bandwidth,
      velocityLimit: params.velocityLimit,
      accelerationLimit: params.accelerationLimit,
      jerkLimit: params.jerkLimit,
      maxJointTorque: params.maxJointTorque,
      sensorCutoff: params.sensorCutoff
    };
  }

  function updatePolicyTarget() {
    const policyPeriod = 1 / Math.max(params.policyHz, EPSILON);
    while (state.time + EPSILON >= state.nextPolicyUpdate) {
      const sampleTime = state.nextPolicyUpdate;
      const nextX = desiredPolicy(sampleTime);
      const nextPose = plant.clampLocalTarget(nextX);
      const basePose = sampleTime <= EPSILON ? nextPose : state.policy.x;
      state.policy = policyReferenceCommand(nextPose, basePose, params.policyHz);
      state.policySamples.push({ t: sampleTime, policy: state.policy.x.y });
      state.nextPolicyUpdate += policyPeriod;
    }
  }

  function step(dt) {
    state.time += dt;
    updatePolicyTarget();

    const controlParams = flowParams();
    state.externalForce = desiredExternalForce(state.time);

    let selectedTarget = state.policy;
    if (params.inputMode === "external") {
      const measured = plant.measuredState();
      state.admittanceTarget = admittance.step(controlParams, measured, state.externalForce, dt);
      const boundedTarget = plant.clampLocalTarget(state.admittanceTarget.x);
      if (length(sub(boundedTarget, state.admittanceTarget.x)) > 1e-6) {
        admittance.x = { ...boundedTarget };
        admittance.v = vec();
        admittance.a = vec();
        state.admittanceTarget = { x: { ...boundedTarget }, v: vec(), a: vec(), jerk: vec() };
      }
      selectedTarget = state.admittanceTarget;
    }

    state.ref = refGenerator.step(selectedTarget, controlParams, dt);
    state.ref.x = plant.clampLocalTarget(state.ref.x);
    refGenerator.x = { ...state.ref.x };
    const dynamics = plant.dynamicsSnapshot(dt);
    const control = controller.compute(
      controlParams,
      plant.measuredState(),
      state.ref,
      dynamics,
      dt
    );
    state.force = control.rawWrench;
    state.appliedWrench = control.wrench;
    state.torque = [...control.tauCommand];
    const plantStep = plant.step(control.tauCommand, controlParams, dt);
    state.mass = plantStep.trueState;
    state.appliedTorque = [...plantStep.actuatorTorque];

    if (state.time - state.lastTraceTime >= 0.005 - EPSILON) {
      state.trace.push({
        t: state.time,
        policy: state.policy.x.y,
        external: state.externalForce.y,
        selected: selectedTarget.x.y,
        ref: state.ref.x.y,
        force: length(state.appliedWrench),
        mass: state.mass.x.y
      });
      state.forceSamples.push({ t: state.time, force: state.externalForce.y });
      state.lastTraceTime = state.time;
    }

    const cutoff = state.time - params.windowSeconds;
    while (state.trace.length > 2 && state.trace[1].t < cutoff) state.trace.shift();
    while (state.policySamples.length > 2 && state.policySamples[1].t < cutoff) state.policySamples.shift();
    while (state.forceSamples.length > 2 && state.forceSamples[1].t < cutoff) state.forceSamples.shift();
  }

  function drawSignal(canvas, points, key, label, color, unit, fixedLimit, options = {}) {
    const dpr = resize(canvas);
    const ctx = canvas.getContext("2d");
    const width = canvas.width;
    const height = canvas.height;
    const padLeft = 36 * dpr;
    const padRight = 12 * dpr;
    const padTop = 28 * dpr;
    const padBottom = 24 * dpr;
    const plotWidth = Math.max(1, width - padLeft - padRight);
    const plotHeight = Math.max(1, height - padTop - padBottom);
    const windowStart = Math.max(0, state.time - params.windowSeconds);
    const visible = points.filter((point) => point.t >= windowStart && point.t <= state.time);
    let previousHoldPoint = null;
    if (options.stepped) {
      for (let i = points.length - 1; i >= 0; i -= 1) {
        if (points[i].t < windowStart && points[i].t <= state.time) {
          previousHoldPoint = points[i];
          break;
        }
      }
    }
    const plotPoints = previousHoldPoint ? [previousHoldPoint, ...visible] : visible;
    const dynamicLimit = plotPoints.reduce((maxValue, point) => Math.max(maxValue, Math.abs(point[key] ?? 0)), 0);
    const yLimit = Math.max(fixedLimit ?? 0, dynamicLimit * 1.15, key === "force" ? 1 : 0.01);

    ctx.fillStyle = "#101820";
    ctx.fillRect(0, 0, width, height);

    const xForTime = (time) => padLeft + ((time - windowStart) / params.windowSeconds) * plotWidth;
    const yForValue = (value) => padTop + (0.5 - value / (2 * yLimit)) * plotHeight;

    ctx.strokeStyle = COLORS.grid;
    ctx.lineWidth = 1;
    for (let i = 0; i <= 3; i += 1) {
      const x = padLeft + (i / 3) * plotWidth;
      ctx.beginPath();
      ctx.moveTo(x, padTop);
      ctx.lineTo(x, padTop + plotHeight);
      ctx.stroke();
    }
    [-1, 0, 1].forEach((ratio) => {
      const y = yForValue(ratio * yLimit);
      ctx.beginPath();
      ctx.moveTo(padLeft, y);
      ctx.lineTo(padLeft + plotWidth, y);
      ctx.stroke();
    });

    ctx.fillStyle = color;
    ctx.font = `${11 * dpr}px ui-sans-serif, system-ui`;
    ctx.textBaseline = "top";
    ctx.fillText(label, 10 * dpr, 8 * dpr);
    ctx.fillStyle = "rgba(255,255,255,0.66)";
    ctx.fillText(`${formatNumber(yLimit, key === "force" ? 1 : 3)} ${unit}`, padLeft, 8 * dpr);

    if (options.stepped ? plotPoints.length >= 1 : visible.length >= 2) {
      ctx.save();
      ctx.beginPath();
      ctx.rect(padLeft, padTop, plotWidth, plotHeight);
      ctx.clip();
      ctx.strokeStyle = color;
      ctx.lineWidth = 2.5 * dpr;
      ctx.beginPath();
      if (options.stepped) {
        let started = false;
        plotPoints.forEach((point, index) => {
          const next = plotPoints[index + 1];
          const startTime = Math.max(point.t, windowStart);
          const endTime = Math.min(next ? next.t : state.time, state.time);
          if (endTime < windowStart || startTime > state.time) return;
          const startX = xForTime(startTime);
          const endX = xForTime(Math.max(startTime, endTime));
          const y = yForValue(point[key]);
          if (!started) {
            ctx.moveTo(startX, y);
            started = true;
          } else {
            ctx.lineTo(startX, y);
          }
          ctx.lineTo(endX, y);
        });
      } else {
        visible.forEach((point, index) => {
          const x = xForTime(point.t);
          const y = yForValue(point[key]);
          if (index === 0) ctx.moveTo(x, y);
          else ctx.lineTo(x, y);
        });
      }
      ctx.stroke();
      ctx.restore();
    }

    const current = plotPoints.length ? plotPoints[plotPoints.length - 1][key] : 0;
    ctx.fillStyle = "rgba(255,255,255,0.78)";
    ctx.font = `${12 * dpr}px ui-sans-serif, system-ui`;
    ctx.textBaseline = "bottom";
    ctx.fillText(`${formatNumber(current, key === "force" ? 1 : 3)} ${unit}`, padLeft, height - 6 * dpr);
    ctx.fillText("now", width - 34 * dpr, height - 6 * dpr);
  }

  function drawMassTrajectory(canvas, fixedLimit) {
    drawSignal(canvas, state.trace, "mass", "end effector y position", COLORS.mass, "m", fixedLimit);
  }

  function draw() {
    const positionLimit = Math.max(0.01, params.amplitude * 1.35);
    const forceLimit = Math.max(1, params.forceAmplitude * 1.35);
    const referenceLabel = params.inputMode === "external" ? "reference from force" : "reference from policy";
    drawSignal(canvases.policy, state.policySamples, "policy", `policy y @ ${formatNumber(params.policyHz, 0)} Hz`, COLORS.command, "m", positionLimit, { stepped: true });
    drawSignal(canvases.external, state.forceSamples, "force", `wrench @ ${formatNumber(params.forceHz, 2)} Hz`, COLORS.external, "N", forceLimit);
    drawSignal(canvases.ref, state.trace, "ref", referenceLabel, COLORS.reference, "m", positionLimit);
    drawMassTrajectory(canvases.mass, positionLimit);
  }

  function frame(timestamp) {
    if (!state.lastTimestamp) state.lastTimestamp = timestamp;
    const elapsed = clamp((timestamp - state.lastTimestamp) / 1000, 0, 0.05);
    state.lastTimestamp = timestamp;
    state.accumulator += elapsed;
    const dt = 1 / CONTROL_HZ;
    while (state.accumulator >= dt) {
      step(dt);
      state.accumulator -= dt;
    }
    draw();
    requestAnimationFrame(frame);
  }

  reset();
  updateValueDisplays();
  updateModeDisplay();
  requestAnimationFrame(frame);
}

function startEquationPopovers() {
  const blocks = Array.from(document.querySelectorAll("[data-equation-block]"));
  if (!blocks.length) return;
  if (blocks.some((block) => block.dataset.equationBound === "true")) return;

  function parts(block) {
    const toggle = block.querySelector(".equation-toggle");
    const trigger = block.querySelector("[data-equation-trigger]");
    const panel = trigger ? document.getElementById(trigger.getAttribute("aria-controls")) : null;
    return { toggle, trigger, panel };
  }

  function syncBlock(block) {
    const { toggle, trigger } = parts(block);
    if (!toggle || !trigger) return;
    trigger.setAttribute("aria-expanded", String(toggle.checked));
    block.classList.toggle("is-equation-open", toggle.checked);
  }

  function closeBlock(block) {
    const { toggle } = parts(block);
    if (!toggle) return;
    toggle.checked = false;
    syncBlock(block);
  }

  function closeAll(except = null) {
    blocks.forEach((block) => {
      if (block !== except) closeBlock(block);
    });
  }

  blocks.forEach((block) => {
    const { toggle } = parts(block);
    if (!toggle) return;

    toggle.addEventListener("change", () => {
      if (toggle.checked) closeAll(block);
      syncBlock(block);
    });
    syncBlock(block);
  });

  document.addEventListener("click", (event) => {
    const target = event.target instanceof Element ? event.target : null;
    if (!target || !target.closest("[data-equation-block]")) closeAll();
  });

  document.addEventListener("keydown", (event) => {
    if (event.key === "Escape") closeAll();
  });
}

function startSetupImageZoom() {
  const setupSection = document.getElementById("setup");
  if (!setupSection) return;

  const overlay = document.createElement("div");
  overlay.className = "image-zoom-overlay";
  overlay.setAttribute("aria-hidden", "true");

  const zoomedImage = document.createElement("img");
  zoomedImage.alt = "";
  overlay.append(zoomedImage);
  document.body.append(overlay);

  const closeZoom = () => {
    overlay.classList.remove("is-open");
    overlay.setAttribute("aria-hidden", "true");
    zoomedImage.removeAttribute("src");
    zoomedImage.alt = "";
  };

  setupSection.querySelectorAll("img").forEach((image) => {
    image.tabIndex = 0;
    image.setAttribute("role", "button");
    image.setAttribute("aria-label", `Enlarge image: ${image.alt}`);
    image.addEventListener("click", () => {
      zoomedImage.src = image.currentSrc || image.src;
      zoomedImage.alt = image.alt;
      overlay.classList.add("is-open");
      overlay.setAttribute("aria-hidden", "false");
    });
    image.addEventListener("keydown", (event) => {
      if (event.key !== "Enter" && event.key !== " ") return;
      event.preventDefault();
      image.click();
    });
  });

  overlay.addEventListener("click", closeZoom);
  document.addEventListener("keydown", (event) => {
    if (event.key === "Escape" && overlay.classList.contains("is-open")) closeZoom();
  });
}

function init() {
  startHero();
  startSignalFlow();
  startEquationPopovers();
  startSetupImageZoom();
  const rlReach = startRLReachDemo();

  const resetOnChange = new Set([
    "stack",
    "trajectoryAmplitude",
    "trajectoryFrequency",
    "policyFrequency",
    "link1",
    "link2",
    "link3",
    "linkMass1",
    "linkMass2",
    "linkMass3",
    "linkCom3",
    "linkInertia3"
  ]);
  const trajectoryState = makeState({
    stack: "C1",
    trajectoryAmplitude: 0.1,
    stiffness: 750,
    manualDamping: 20,
    mass: 1
  });
  const trajectory = new Simulation(
    "trajectory",
    document.getElementById("trajectory-canvas"),
    document.getElementById("trajectory-readout"),
    trajectoryState,
    document.getElementById("tracking-error-canvas")
  );
  const trajectoryControls = document.getElementById("trajectory-controls");
  const renderTrajectoryControls = () => buildControls(
    trajectoryControls,
    trajectoryState,
    groupsForDemo("trajectory", trajectoryState),
    (key) => {
      if (resetOnChange.has(key)) trajectory.reset();
      if (key === "stack") renderTrajectoryControls();
    },
    () => trajectory.reset()
  );
  renderTrajectoryControls();
  trajectory.start();

  const guidanceState = makeState({
    stack: "C1",
    mass: 1
  });
  const guidance = new Simulation(
    "guidance",
    document.getElementById("guidance-canvas"),
    document.getElementById("guidance-readout"),
    guidanceState
  );
  const guidanceControls = document.getElementById("guidance-controls");
  const renderGuidanceControls = () => buildControls(
    guidanceControls,
    guidanceState,
    groupsForDemo("guidance", guidanceState),
    (key) => {
      if (resetOnChange.has(key)) {
        guidance.reset();
      }
    },
    () => guidance.reset()
  );
  renderGuidanceControls();
  guidance.start();

  window.PAKT_STACKS = STACKS;
  window.PAKT_DEMOS = { trajectory, guidance, rlReach };

  const captureTarget = new URLSearchParams(window.location.search).get("capture");
  if (captureTarget) {
    requestAnimationFrame(() => {
      document.getElementById(captureTarget)?.scrollIntoView({ block: "start" });
    });
  }
}

if (typeof document !== "undefined") {
  document.addEventListener("DOMContentLoaded", init);
}

if (typeof module !== "undefined") {
  module.exports = {
    shouldStoreDemoTransition
  };
}
