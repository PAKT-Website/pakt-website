"use strict";

const LOG_SQRT_TWO_PI = 0.5 * Math.log(2 * Math.PI);
const SQUASH_EPSILON = 1e-6;

const SAC_DEFAULTS = {
  actorHidden: [64, 64],
  criticHidden: [64, 64],
  actorLr: 3e-4,
  criticLr: 3e-4,
  alphaLr: 3e-4,
  targetTau: 0.005,
  logStdMin: -5,
  logStdMax: 2,
  initialLogStd: -0.5,
  targetEntropy: null,
  gradClip: 100
};

function clamp(value, min, max) {
  return Math.min(max, Math.max(min, value));
}

function zeros(length) {
  return Array.from({ length }, () => 0);
}

function addInto(target, source) {
  for (let i = 0; i < target.length; i += 1) target[i] += source[i] || 0;
}

class SeededNoise {
  constructor(seed = 1) {
    this.state = seed >>> 0;
    this.nextGaussian = null;
  }

  uniform() {
    this.state = (1664525 * this.state + 1013904223) >>> 0;
    return this.state / 0x100000000;
  }

  gaussian() {
    if (this.nextGaussian !== null) {
      const value = this.nextGaussian;
      this.nextGaussian = null;
      return value;
    }
    const u1 = Math.max(1e-12, this.uniform());
    const u2 = Math.max(1e-12, this.uniform());
    const r = Math.sqrt(-2 * Math.log(u1));
    const theta = 2 * Math.PI * u2;
    this.nextGaussian = r * Math.sin(theta);
    return r * Math.cos(theta);
  }
}

class ReplayBuffer {
  constructor(capacity = 1) {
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
    this.items.push(transition);
    while (this.items.length > this.capacity) this.items.shift();
  }

  sample(count, rng) {
    if (this.items.length === 0 || count <= 0) return [];
    return Array.from({ length: count }, () => {
      const index = Math.min(this.items.length - 1, Math.floor(rng.uniform() * this.items.length));
      return this.items[index];
    });
  }
}

function createDense(rng, inputDim, outputDim, scale = null, bias = 0) {
  const initScale = scale ?? Math.sqrt(2 / Math.max(1, inputDim + outputDim));
  return {
    inputDim,
    outputDim,
    w: Array.from({ length: inputDim * outputDim }, () => rng.gaussian() * initScale),
    b: Array.from({ length: outputDim }, () => bias)
  };
}

function cloneDense(layer) {
  return {
    inputDim: layer.inputDim,
    outputDim: layer.outputDim,
    w: [...layer.w],
    b: [...layer.b]
  };
}

function zeroDenseGrad(layer) {
  return { w: zeros(layer.w.length), b: zeros(layer.b.length) };
}

function denseForward(layer, input, activation = "linear") {
  const output = zeros(layer.outputDim);
  for (let o = 0; o < layer.outputDim; o += 1) {
    let value = layer.b[o] || 0;
    const offset = o * layer.inputDim;
    for (let i = 0; i < layer.inputDim; i += 1) value += layer.w[offset + i] * (input[i] || 0);
    output[o] = activation === "tanh" ? Math.tanh(value) : value;
  }
  return { input, output, activation };
}

function denseBackward(layer, cache, gradOutput, gradLayer = null) {
  const gradInput = zeros(layer.inputDim);
  for (let o = 0; o < layer.outputDim; o += 1) {
    const derivative = cache.activation === "tanh" ? 1 - cache.output[o] * cache.output[o] : 1;
    const grad = (gradOutput[o] || 0) * derivative;
    const offset = o * layer.inputDim;
    if (gradLayer) gradLayer.b[o] += grad;
    for (let i = 0; i < layer.inputDim; i += 1) {
      if (gradLayer) gradLayer.w[offset + i] += grad * (cache.input[i] || 0);
      gradInput[i] += layer.w[offset + i] * grad;
    }
  }
  return gradInput;
}

function createDenseOpt(layer) {
  return {
    mw: zeros(layer.w.length),
    vw: zeros(layer.w.length),
    mb: zeros(layer.b.length),
    vb: zeros(layer.b.length)
  };
}

function adamArray(values, grads, m, v, lr, step, gradClip) {
  const beta1 = 0.9;
  const beta2 = 0.999;
  const eps = 1e-8;
  const b1Correction = 1 - beta1 ** step;
  const b2Correction = 1 - beta2 ** step;
  for (let i = 0; i < values.length; i += 1) {
    const grad = clamp(grads[i] || 0, -gradClip, gradClip);
    m[i] = beta1 * m[i] + (1 - beta1) * grad;
    v[i] = beta2 * v[i] + (1 - beta2) * grad * grad;
    const mHat = m[i] / b1Correction;
    const vHat = v[i] / b2Correction;
    values[i] -= lr * mHat / (Math.sqrt(vHat) + eps);
  }
}

function adamDense(layer, gradLayer, opt, lr, step, gradClip) {
  adamArray(layer.w, gradLayer.w, opt.mw, opt.vw, lr, step, gradClip);
  adamArray(layer.b, gradLayer.b, opt.mb, opt.vb, lr, step, gradClip);
}

function createActor(rng, obsDim, actionDim, config) {
  return {
    h1: createDense(rng, obsDim, config.actorHidden[0]),
    h2: createDense(rng, config.actorHidden[0], config.actorHidden[1]),
    mean: createDense(rng, config.actorHidden[1], actionDim, 0.02),
    logStd: createDense(rng, config.actorHidden[1], actionDim, 0.02, config.initialLogStd)
  };
}

function cloneActor(actor) {
  return {
    h1: cloneDense(actor.h1),
    h2: cloneDense(actor.h2),
    mean: cloneDense(actor.mean),
    logStd: cloneDense(actor.logStd)
  };
}

function zeroActorGrad(actor) {
  return {
    h1: zeroDenseGrad(actor.h1),
    h2: zeroDenseGrad(actor.h2),
    mean: zeroDenseGrad(actor.mean),
    logStd: zeroDenseGrad(actor.logStd)
  };
}

function createActorOpt(actor) {
  return {
    step: 0,
    h1: createDenseOpt(actor.h1),
    h2: createDenseOpt(actor.h2),
    mean: createDenseOpt(actor.mean),
    logStd: createDenseOpt(actor.logStd)
  };
}

function adamActor(actor, grads, opt, lr, gradClip) {
  opt.step += 1;
  adamDense(actor.h1, grads.h1, opt.h1, lr, opt.step, gradClip);
  adamDense(actor.h2, grads.h2, opt.h2, lr, opt.step, gradClip);
  adamDense(actor.mean, grads.mean, opt.mean, lr, opt.step, gradClip);
  adamDense(actor.logStd, grads.logStd, opt.logStd, lr, opt.step, gradClip);
}

function actorForward(actor, obs, config, rng = null, deterministic = false) {
  const c1 = denseForward(actor.h1, obs, "tanh");
  const c2 = denseForward(actor.h2, c1.output, "tanh");
  const meanCache = denseForward(actor.mean, c2.output);
  const logStdCache = denseForward(actor.logStd, c2.output);
  const mean = meanCache.output;
  const rawLogStd = logStdCache.output;
  const logStd = rawLogStd.map((value) => clamp(value, config.logStdMin, config.logStdMax));
  const std = logStd.map((value) => Math.exp(value));
  const eps = mean.map(() => (deterministic || !rng ? 0 : rng.gaussian()));
  const preTanh = mean.map((value, index) => value + std[index] * eps[index]);
  const action = preTanh.map((value) => Math.tanh(value));
  let logProb = 0;
  for (let i = 0; i < action.length; i += 1) {
    logProb += -0.5 * eps[i] * eps[i] - logStd[i] - LOG_SQRT_TWO_PI;
    logProb -= Math.log(Math.max(SQUASH_EPSILON, 1 - action[i] * action[i]));
  }
  return {
    action,
    meanAction: mean.map((value) => Math.tanh(value)),
    logProb,
    cache: { c1, c2, meanCache, logStdCache, mean, rawLogStd, logStd, std, eps, action }
  };
}

function actorBackward(actor, cache, gradMean, gradLogStd, grads, config) {
  const rawGradLogStd = gradLogStd.map((grad, index) => (
    cache.rawLogStd[index] <= config.logStdMin || cache.rawLogStd[index] >= config.logStdMax ? 0 : grad
  ));
  const gradFromMean = denseBackward(actor.mean, cache.meanCache, gradMean, grads.mean);
  const gradFromLogStd = denseBackward(actor.logStd, cache.logStdCache, rawGradLogStd, grads.logStd);
  addInto(gradFromMean, gradFromLogStd);
  const gradH1Out = denseBackward(actor.h2, cache.c2, gradFromMean, grads.h2);
  denseBackward(actor.h1, cache.c1, gradH1Out, grads.h1);
}

function createCritic(rng, obsDim, actionDim, config) {
  const inputDim = obsDim + actionDim;
  const dims = [inputDim, ...config.criticHidden, 1];
  return {
    layers: dims.slice(1).map((outputDim, index) => createDense(rng, dims[index], outputDim))
  };
}

function cloneCritic(critic) {
  return { layers: critic.layers.map(cloneDense) };
}

function zeroCriticGrad(critic) {
  return { layers: critic.layers.map(zeroDenseGrad) };
}

function createCriticOpt(critic) {
  return {
    step: 0,
    layers: critic.layers.map(createDenseOpt)
  };
}

function criticForward(critic, obs, action) {
  let value = [...obs, ...action];
  const caches = [];
  for (let i = 0; i < critic.layers.length; i += 1) {
    const activation = i === critic.layers.length - 1 ? "linear" : "tanh";
    const cache = denseForward(critic.layers[i], value, activation);
    caches.push(cache);
    value = cache.output;
  }
  return { value: value[0], caches };
}

function criticBackward(critic, caches, dOutput, grads = null) {
  let grad = [dOutput];
  for (let i = critic.layers.length - 1; i >= 0; i -= 1) {
    grad = denseBackward(critic.layers[i], caches[i], grad, grads ? grads.layers[i] : null);
  }
  return grad;
}

function adamCritic(critic, grads, opt, lr, gradClip) {
  opt.step += 1;
  for (let i = 0; i < critic.layers.length; i += 1) {
    adamDense(critic.layers[i], grads.layers[i], opt.layers[i], lr, opt.step, gradClip);
  }
}

function polyakCritic(target, source, tau) {
  for (let layerIndex = 0; layerIndex < target.layers.length; layerIndex += 1) {
    const targetLayer = target.layers[layerIndex];
    const sourceLayer = source.layers[layerIndex];
    for (let i = 0; i < targetLayer.w.length; i += 1) {
      targetLayer.w[i] += tau * (sourceLayer.w[i] - targetLayer.w[i]);
    }
    for (let i = 0; i < targetLayer.b.length; i += 1) {
      targetLayer.b[i] += tau * (sourceLayer.b[i] - targetLayer.b[i]);
    }
  }
}

function normalizeTransition(raw, obsDim, actionDim) {
  const observation = Array.from({ length: obsDim }, (_, index) => Number(raw.observation?.[index]) || 0);
  const nextObservation = Array.from({ length: obsDim }, (_, index) => Number(raw.nextObservation?.[index]) || 0);
  const action = Array.from({ length: actionDim }, (_, index) => clamp(Number(raw.action?.[index]) || 0, -1, 1));
  const done = Boolean(raw.done);
  return {
    observation,
    action,
    nextObservation,
    reward: Number(raw.reward) || 0,
    done,
    mask: "mask" in raw ? Number(raw.mask) || 0 : done ? 0 : 1,
    intervened: Boolean(raw.intervened),
    source: String(raw.source || "policy")
  };
}

class SACAgent {
  constructor(options) {
    this.obsDim = options.obsDim;
    this.actionDim = options.actionDim;
    this.config = {
      ...SAC_DEFAULTS,
      targetEntropy: -options.actionDim / 2,
      ...(options.config || {})
    };
    this.rng = new SeededNoise(Number.isFinite(Number(options.seed)) ? Number(options.seed) : 1);
    this.actor = createActor(this.rng, this.obsDim, this.actionDim, this.config);
    this.critics = [
      createCritic(this.rng, this.obsDim, this.actionDim, this.config),
      createCritic(this.rng, this.obsDim, this.actionDim, this.config)
    ];
    this.targetCritics = this.critics.map(cloneCritic);
    this.actorOpt = createActorOpt(this.actor);
    this.criticOpts = this.critics.map(createCriticOpt);
    this.alphaOpt = { step: 0, m: 0, v: 0 };
    this.logAlpha = Math.log(1e-2);
    this.updateCount = 0;
    this.diagnostics = {
      criticLoss: 0,
      actorLoss: 0,
      temperatureLoss: 0,
      entropy: 0,
      alpha: Math.exp(this.logAlpha)
    };
  }

  alpha() {
    return clamp(Math.exp(this.logAlpha), 1e-5, 10);
  }

  actorSnapshot() {
    return {
      actor: cloneActor(this.actor),
      obsDim: this.obsDim,
      actionDim: this.actionDim,
      logStdMin: this.config.logStdMin,
      logStdMax: this.config.logStdMax
    };
  }

  sampleBatch(onlineReplay, demoReplay, batchSize) {
    if (demoReplay.size > 0) {
      const demoCount = Math.floor(batchSize / 2);
      const onlineCount = batchSize - demoCount;
      return [
        ...onlineReplay.sample(onlineCount, this.rng),
        ...demoReplay.sample(demoCount, this.rng)
      ];
    }
    return onlineReplay.sample(batchSize, this.rng);
  }

  trainCritics(batch, discount) {
    const grads = this.critics.map(zeroCriticGrad);
    let criticLoss = 0;
    for (const transition of batch) {
      const nextPolicy = actorForward(this.actor, transition.nextObservation, this.config, this.rng);
      const targetQ = Math.min(
        criticForward(this.targetCritics[0], transition.nextObservation, nextPolicy.action).value,
        criticForward(this.targetCritics[1], transition.nextObservation, nextPolicy.action).value
      );
      const softTargetQ = targetQ - this.alpha() * nextPolicy.logProb;
      const y = transition.reward + discount * transition.mask * softTargetQ;
      for (let criticIndex = 0; criticIndex < this.critics.length; criticIndex += 1) {
        const pred = criticForward(this.critics[criticIndex], transition.observation, transition.action);
        const error = pred.value - y;
        criticLoss += error * error;
        criticBackward(
          this.critics[criticIndex],
          pred.caches,
          (2 * error) / Math.max(1, batch.length * this.critics.length),
          grads[criticIndex]
        );
      }
    }
    for (let criticIndex = 0; criticIndex < this.critics.length; criticIndex += 1) {
      adamCritic(this.critics[criticIndex], grads[criticIndex], this.criticOpts[criticIndex], this.config.criticLr, this.config.gradClip);
      polyakCritic(this.targetCritics[criticIndex], this.critics[criticIndex], this.config.targetTau);
    }
    return criticLoss / Math.max(1, batch.length * this.critics.length);
  }

  trainActorAndTemperature(batch) {
    const actorGrads = zeroActorGrad(this.actor);
    const alpha = this.alpha();
    let actorLoss = 0;
    let temperatureLoss = 0;
    let temperatureGrad = 0;
    let entropy = 0;
    for (const transition of batch) {
      const policy = actorForward(this.actor, transition.observation, this.config, this.rng);
      const q1 = criticForward(this.critics[0], transition.observation, policy.action);
      const q2 = criticForward(this.critics[1], transition.observation, policy.action);
      const gradInput1 = criticBackward(this.critics[0], q1.caches, 1);
      const gradInput2 = criticBackward(this.critics[1], q2.caches, 1);
      const qGradAction = [];
      for (let axis = 0; axis < this.actionDim; axis += 1) {
        const index = this.obsDim + axis;
        qGradAction[axis] = ((gradInput1[index] || 0) + (gradInput2[index] || 0)) * 0.5;
      }
      const gradMean = zeros(this.actionDim);
      const gradLogStd = zeros(this.actionDim);
      for (let axis = 0; axis < this.actionDim; axis += 1) {
        const action = policy.cache.action[axis];
        const std = policy.cache.std[axis];
        const eps = policy.cache.eps[axis];
        const dLossDz = -qGradAction[axis] * (1 - action * action) + alpha * 2 * action;
        gradMean[axis] = dLossDz / Math.max(1, batch.length);
        gradLogStd[axis] = (dLossDz * std * eps - alpha) / Math.max(1, batch.length);
      }
      actorBackward(this.actor, policy.cache, gradMean, gradLogStd, actorGrads, this.config);
      const qMean = (q1.value + q2.value) * 0.5;
      actorLoss += alpha * policy.logProb - qMean;
      temperatureLoss += -this.logAlpha * (policy.logProb + this.config.targetEntropy);
      temperatureGrad += -(policy.logProb + this.config.targetEntropy);
      entropy += -policy.logProb;
    }
    adamActor(this.actor, actorGrads, this.actorOpt, this.config.actorLr, this.config.gradClip);
    this.updateAlpha(temperatureGrad / Math.max(1, batch.length));
    return {
      actorLoss: actorLoss / Math.max(1, batch.length),
      temperatureLoss: temperatureLoss / Math.max(1, batch.length),
      entropy: entropy / Math.max(1, batch.length)
    };
  }

  updateAlpha(grad) {
    const beta1 = 0.9;
    const beta2 = 0.999;
    const eps = 1e-8;
    this.alphaOpt.step += 1;
    const clippedGrad = clamp(grad, -this.config.gradClip, this.config.gradClip);
    this.alphaOpt.m = beta1 * this.alphaOpt.m + (1 - beta1) * clippedGrad;
    this.alphaOpt.v = beta2 * this.alphaOpt.v + (1 - beta2) * clippedGrad * clippedGrad;
    const mHat = this.alphaOpt.m / (1 - beta1 ** this.alphaOpt.step);
    const vHat = this.alphaOpt.v / (1 - beta2 ** this.alphaOpt.step);
    this.logAlpha = clamp(this.logAlpha - this.config.alphaLr * mHat / (Math.sqrt(vHat) + eps), -10, 2);
  }

  trainIteration(batch, discount) {
    const criticOnlyLoss = this.trainCritics(batch, discount);
    const criticFullLoss = this.trainCritics(batch, discount);
    const actorInfo = this.trainActorAndTemperature(batch);
    this.updateCount += 1;
    this.diagnostics = {
      criticLoss: (criticOnlyLoss + criticFullLoss) * 0.5,
      actorLoss: actorInfo.actorLoss,
      temperatureLoss: actorInfo.temperatureLoss,
      entropy: actorInfo.entropy,
      alpha: this.alpha()
    };
    return this.diagnostics;
  }
}

let agent = null;
let onlineReplay = new ReplayBuffer(1);
let demoReplay = new ReplayBuffer(1);
let generation = 0;

function postSnapshot(reason = "snapshot") {
  if (!agent) return;
  self.postMessage({
    type: "snapshot",
    generation,
    reason,
    updateCount: agent.updateCount,
    diagnostics: agent.diagnostics,
    onlineSize: onlineReplay.size,
    demoSize: demoReplay.size,
    snapshot: agent.actorSnapshot()
  });
}

function postTrained() {
  if (!agent) return;
  self.postMessage({
    type: "trained",
    generation,
    updateCount: agent.updateCount,
    diagnostics: agent.diagnostics,
    onlineSize: onlineReplay.size,
    demoSize: demoReplay.size
  });
}

function initialize(data, clearReplay = true) {
  generation = Number(data.generation) || 0;
  agent = new SACAgent({
    obsDim: Number(data.obsDim) || 4,
    actionDim: Number(data.actionDim) || 2,
    seed: Number.isFinite(Number(data.seed)) ? Number(data.seed) : 1,
    config: data.config || {}
  });
  if (clearReplay) {
    onlineReplay = new ReplayBuffer(Number(data.onlineCapacity) || 1);
    demoReplay = new ReplayBuffer(Number(data.demoCapacity) || 1);
  } else {
    onlineReplay.setCapacity(Number(data.onlineCapacity) || onlineReplay.capacity);
    demoReplay.setCapacity(Number(data.demoCapacity) || demoReplay.capacity);
  }
  postSnapshot("init");
}

self.onmessage = (event) => {
  const data = event.data || {};
  if (data.type === "init") {
    initialize(data, true);
    return;
  }
  if (!agent && data.type !== "reset") return;

  if (data.type === "reset") {
    initialize(data, Boolean(data.clearReplay));
    return;
  }

  if (data.generation !== generation) return;

  if (data.type === "capacity") {
    if (Number.isFinite(data.onlineCapacity)) onlineReplay.setCapacity(data.onlineCapacity);
    if (Number.isFinite(data.demoCapacity)) demoReplay.setCapacity(data.demoCapacity);
    return;
  }

  if (data.type === "transition") {
    const transition = normalizeTransition(data.transition || {}, agent.obsDim, agent.actionDim);
    if (data.buffer === "online" || data.buffer === "both") onlineReplay.push(transition);
    if (data.buffer === "demo" || data.buffer === "both") demoReplay.push(transition);
    return;
  }

  if (data.type === "train") {
    const updates = clamp(Math.floor(Number(data.updates) || 0), 0, 128);
    const batchSize = clamp(Math.floor(Number(data.batchSize) || 256), 2, 512);
    const trainingStarts = clamp(Math.floor(Number(data.trainingStarts) || 0), 0, 1000000);
    const discount = clamp(Number.isFinite(Number(data.discount)) ? Number(data.discount) : 0.97, 0, 0.999);
    const publishPeriod = Math.max(1, Math.floor(Number(data.publishPeriod) || 50));
    let published = false;
    if (onlineReplay.size >= trainingStarts && onlineReplay.size > 0) {
      for (let i = 0; i < updates; i += 1) {
        const batch = agent.sampleBatch(onlineReplay, demoReplay, batchSize);
        if (batch.length < 2) break;
        agent.trainIteration(batch, discount);
        if (agent.updateCount % publishPeriod === 0) {
          postSnapshot("publish");
          published = true;
        }
      }
    }
    postTrained();
    if (!published && data.forceSnapshot) postSnapshot("forced");
  }
};
