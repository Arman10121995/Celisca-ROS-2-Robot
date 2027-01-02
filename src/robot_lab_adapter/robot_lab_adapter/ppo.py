"""Proximal policy optimisation for the legged trainer (torch, CPU or GPU).

A Gaussian MLP actor and an MLP critic (ELU), generalized advantage
estimation, clipped surrogate and value losses, an entropy bonus and the
adaptive learning rate of rsl_rl (KL target).  Observations are normalised
with running statistics, which ``export_onnx`` folds into the first layer,
so the exported network maps raw contract observations to raw actions.

``export_onnx`` writes the ONNX protobuf directly (Gemm and Elu nodes), so
no ``onnx`` package is needed; onnxruntime runs the result.
"""
from __future__ import annotations

import struct

import numpy as np
import torch
from torch import nn


class RunningNorm(nn.Module):
    """Running mean/variance of observations (frozen after training)."""

    def __init__(self, size, epsilon=1e-2):
        super().__init__()
        self.register_buffer('mean', torch.zeros(size))
        self.register_buffer('var', torch.ones(size))
        self.register_buffer('count', torch.tensor(epsilon))

    def update(self, batch):
        mean, var, count = batch.mean(0), batch.var(0, unbiased=False), batch.shape[0]
        delta, total = mean - self.mean, self.count + count
        self.mean += delta * count / total
        self.var = (self.var * self.count + var * count + delta ** 2 * self.count * count / total) / total
        self.count = total

    def forward(self, x):
        return (x - self.mean) / torch.sqrt(self.var + 1e-8)


def mlp(sizes):
    layers = []
    for i in range(len(sizes) - 1):
        layers.append(nn.Linear(sizes[i], sizes[i + 1]))
        if i < len(sizes) - 2:
            layers.append(nn.ELU())
    return nn.Sequential(*layers)


class ActorCritic(nn.Module):
    """``critic_extra``: inputs that only the critic gets, such as the robot's true speed."""

    def __init__(self, obs_dim, act_dim, hidden=(512, 256, 128), init_std=1.0, critic_extra=0):
        super().__init__()
        self.norm = RunningNorm(obs_dim)
        self.actor = mlp([obs_dim, *hidden, act_dim])
        self.critic = mlp([obs_dim + critic_extra, *hidden, 1])
        self.norm_extra = RunningNorm(critic_extra) if critic_extra else None
        self.log_std = nn.Parameter(torch.full((act_dim,), float(np.log(init_std))))

    def distribution(self, obs, noise_scale=None):
        mean = self.actor(self.norm(obs))
        std = self.log_std.exp().expand_as(mean)
        return torch.distributions.Normal(mean, std if noise_scale is None else std * noise_scale)

    def value(self, obs, extra=None):
        inputs = self.norm(obs)
        if self.norm_extra is not None:
            inputs = torch.cat([inputs, self.norm_extra(extra)], dim=-1)
        return self.critic(inputs).squeeze(-1)

    @torch.no_grad()
    def act(self, obs, deterministic=False, extra=None):
        dist = self.distribution(obs)
        action = dist.mean if deterministic else dist.sample()
        return action, dist.log_prob(action).sum(-1), self.value(obs, extra)


# A mirrored sample whose action the present policy takes less than e^-3 times as often as
# the original's has no gradient left: PPO's ratio is about 0, or clipped.
_MIRROR_REACH = 3.0


class PPO:
    def __init__(self, obs_dim, act_dim, num_envs, steps, device='cpu', learning_rate=1e-3,
                 gamma=0.99, lam=0.95, clip=0.2, epochs=5, minibatches=4, entropy=0.01,
                 value_coef=1.0, max_grad_norm=1.0, desired_kl=0.01, hidden=(512, 256, 128),
                 normalize=True, init_std=1.0, mirror=None, mirror_samples=False, mirror_loss=0.0,
                 quiet_share=0.0, quiet_noise=0.4, critic_extra=0, mirror_extra=None):
        self.device = torch.device(device)
        # legged_symmetry.mirror_map's four arrays: mirrored x is sign * x[..., index].
        self.mirror = None if mirror is None else [
            torch.as_tensor(a, device=self.device, dtype=torch.long if i % 2 == 0 else torch.float32)
            for i, a in enumerate(mirror)]
        self.mirror_samples, self.mirror_loss = bool(mirror_samples), float(mirror_loss)
        if self.mirror is None and (self.mirror_samples or self.mirror_loss):
            raise ValueError('mirrored training needs the mirror map')
        # The signs of the critic's extra inputs in the mirror.
        self.mirror_extra = None if mirror_extra is None or not critic_extra else torch.as_tensor(
            mirror_extra, device=self.device, dtype=torch.float32)
        if critic_extra and self.mirror_samples and self.mirror_extra is None:
            raise ValueError('mirrored samples need the signs of the critic\'s extra inputs')
        # A share of the robots acts with quiet_noise times the action noise, so a
        # policy that only moves while the noise shakes it earns less there.
        if not 0 <= quiet_share <= 1 or not 0 < quiet_noise <= 1:
            raise ValueError('quiet_share must be 0-1 and quiet_noise above 0, at most 1')
        self.noise_scale = None
        if quiet_share:
            quiet = np.floor(np.arange(1, num_envs + 1) * quiet_share) > np.floor(np.arange(num_envs) * quiet_share)
            self.noise_scale = torch.as_tensor(np.where(quiet, quiet_noise, 1.0)[:, None],
                                               device=self.device, dtype=torch.float32)
        # normalize=False keeps the identity normaliser (a warm start from a
        # network that expects raw observations).
        self.normalize = normalize
        self.model = ActorCritic(obs_dim, act_dim, hidden, init_std, critic_extra).to(self.device)
        self.optimizer = torch.optim.Adam(self.model.parameters(), lr=learning_rate)
        self.lr = learning_rate
        self.gamma, self.lam, self.clip = gamma, lam, clip
        self.epochs, self.minibatches = epochs, minibatches
        self.entropy, self.value_coef = entropy, value_coef
        self.max_grad_norm, self.desired_kl = max_grad_norm, desired_kl
        shape = (steps, num_envs)
        self.obs = torch.zeros(*shape, obs_dim, device=self.device)
        self.extra = torch.zeros(*shape, critic_extra, device=self.device)
        self.actions = torch.zeros(*shape, act_dim, device=self.device)
        self.log_probs = torch.zeros(shape, device=self.device)
        self.values = torch.zeros(shape, device=self.device)
        self.rewards = torch.zeros(shape, device=self.device)
        self.dones = torch.zeros(shape, device=self.device)
        self.means = torch.zeros(*shape, act_dim, device=self.device)
        self.stds = torch.zeros(*shape, act_dim, device=self.device)
        self.step = 0

    def mirror_obs(self, obs):
        return obs[..., self.mirror[0]] * self.mirror[1]

    def mirror_actions(self, actions):
        return actions[..., self.mirror[2]] * self.mirror[3]

    def act(self, obs, extra=None):
        obs = torch.as_tensor(obs, device=self.device)
        if extra is not None:
            self.extra[self.step] = extra = torch.as_tensor(extra, device=self.device)
        with torch.no_grad():
            dist = self.model.distribution(obs, self.noise_scale)
            action = dist.sample()
            self.obs[self.step] = obs
            self.actions[self.step] = action
            self.log_probs[self.step] = dist.log_prob(action).sum(-1)
            self.values[self.step] = self.model.value(obs, extra)
            self.means[self.step] = dist.mean
            self.stds[self.step] = dist.stddev
        return action.cpu().numpy()

    def record(self, reward, done, timeout):
        reward = torch.as_tensor(reward, device=self.device, dtype=torch.float32)
        done = torch.as_tensor(done, device=self.device, dtype=torch.float32)
        # Bootstrap time-outs with the state's value (as rsl_rl): the episode
        # was cut, not ended.
        reward = reward + self.gamma * self.values[self.step] * torch.as_tensor(
            timeout, device=self.device, dtype=torch.float32)
        self.rewards[self.step] = reward
        self.dones[self.step] = done
        self.step += 1

    def update(self, last_obs, last_extra=None):
        with torch.no_grad():
            last_value = self.model.value(
                torch.as_tensor(last_obs, device=self.device),
                None if last_extra is None else torch.as_tensor(last_extra, device=self.device))
        advantages = torch.zeros_like(self.rewards)
        gae = torch.zeros_like(last_value)
        for t in reversed(range(self.step)):
            next_value = last_value if t == self.step - 1 else self.values[t + 1]
            not_done = 1.0 - self.dones[t]
            delta = self.rewards[t] + self.gamma * next_value * not_done - self.values[t]
            gae = delta + self.gamma * self.lam * not_done * gae
            advantages[t] = gae
        returns = advantages + self.values
        flat = lambda x: x[:self.step].flatten(0, 1)  # noqa: E731
        obs, actions, old_log_probs = flat(self.obs), flat(self.actions), flat(self.log_probs)
        old_values, returns, advantages = flat(self.values), flat(returns), flat(advantages)
        old_means, old_stds, extra = flat(self.means), flat(self.stds), flat(self.extra)
        scales = None if self.noise_scale is None else self.noise_scale.repeat(self.step, 1)
        advantages = (advantages - advantages.mean()) / (advantages.std() + 1e-8)
        if self.mirror_samples:
            # Each sample also counts as its mirror image, drawn by the mirrored rollout
            # policy: its old probability is the original's. The rollout policy's own
            # would push a lopsided policy away from actions it never takes.
            mirrored_obs, mirrored_actions = self.mirror_obs(obs), self.mirror_actions(actions)
            mirrored_extra = extra if self.mirror_extra is None else extra * self.mirror_extra
            with torch.no_grad():
                dist = self.model.distribution(mirrored_obs, scales)
                mirrored_values = self.model.value(mirrored_obs, mirrored_extra)
                # A lopsided policy never takes most mirrored actions. Those samples would
                # only dilute the gradient of the others, so they are left out.
                used = dist.log_prob(mirrored_actions).sum(-1) - old_log_probs > -_MIRROR_REACH
            mirror_used = float(used.float().mean())
            obs, actions = torch.cat([obs, mirrored_obs[used]]), torch.cat([actions, mirrored_actions[used]])
            old_log_probs = torch.cat([old_log_probs, old_log_probs[used]])
            extra = torch.cat([extra, mirrored_extra[used]])
            old_values = torch.cat([old_values, mirrored_values[used]])
            old_means, old_stds = torch.cat([old_means, dist.mean[used]]), torch.cat([old_stds, dist.stddev[used]])
            returns, advantages = torch.cat([returns, returns[used]]), torch.cat([advantages, advantages[used]])
            scales = None if scales is None else torch.cat([scales, scales[used]])
        size = obs.shape[0]
        batch = size // self.minibatches
        stats = dict(value_loss=0.0, surrogate_loss=0.0, entropy=0.0, kl=0.0)
        if self.mirror is not None:
            stats['mirror_error'] = 0.0
        updates = 0
        for _ in range(self.epochs):
            order = torch.randperm(size, device=self.device)
            for start in range(0, size - batch + 1, batch):
                index = order[start:start + batch]
                dist = self.model.distribution(obs[index], None if scales is None else scales[index])
                log_prob = dist.log_prob(actions[index]).sum(-1)
                with torch.no_grad():
                    kl = torch.sum(torch.log(dist.stddev / old_stds[index] + 1e-5)
                                   + (old_stds[index] ** 2 + (old_means[index] - dist.mean) ** 2)
                                   / (2.0 * dist.stddev ** 2) - 0.5, dim=-1).mean()
                # A frozen actor has no KL; adapting then would only ratchet the
                # rate to its cap for the first real actor update.
                if self.desired_kl and self.model.log_std.requires_grad:
                    if kl > 2.0 * self.desired_kl:
                        self.lr = max(1e-5, self.lr / 1.5)
                    elif 0.0 < kl < self.desired_kl / 2.0:
                        self.lr = min(1e-2, self.lr * 1.5)
                    for group in self.optimizer.param_groups:
                        group['lr'] = self.lr
                ratio = torch.exp(log_prob - old_log_probs[index])
                surrogate = -torch.min(ratio * advantages[index],
                                       torch.clamp(ratio, 1 - self.clip, 1 + self.clip) * advantages[index]).mean()
                value = self.model.value(obs[index], extra[index])
                clipped = old_values[index] + (value - old_values[index]).clamp(-self.clip, self.clip)
                value_loss = torch.max((value - returns[index]) ** 2, (clipped - returns[index]) ** 2).mean()
                entropy = dist.entropy().sum(-1).mean()
                loss = surrogate + self.value_coef * value_loss - self.entropy * entropy
                if self.mirror is not None:
                    # How far the mean action is from the mirrored one of the mirrored state.
                    with torch.set_grad_enabled(self.mirror_loss > 0):
                        mirrored = self.model.distribution(self.mirror_obs(obs[index])).mean
                        mirror_error = ((mirrored - self.mirror_actions(dist.mean.detach())) ** 2).mean()
                    if self.mirror_loss:
                        loss = loss + self.mirror_loss * mirror_error
                    stats['mirror_error'] += float(mirror_error.detach())
                self.optimizer.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(self.model.parameters(), self.max_grad_norm)
                self.optimizer.step()
                stats['value_loss'] += float(value_loss.detach())
                stats['surrogate_loss'] += float(surrogate.detach())
                stats['entropy'] += float(entropy.detach())
                stats['kl'] += float(kl)
                updates += 1
        # The normaliser moves only between iterations, so the log
        # probabilities stored during a rollout stay those of its policy.
        if self.normalize:
            with torch.no_grad():
                self.model.norm.update(obs)
                if self.model.norm_extra is not None:
                    self.model.norm_extra.update(extra)
        self.step = 0
        stats = {k: v / max(1, updates) for k, v in stats.items()}
        if self.mirror_samples:
            stats['mirror_used'] = mirror_used
        stats.update(learning_rate=self.lr, action_std=float(self.model.log_std.detach().exp().mean()))
        return stats

    def init_actor(self, layers, input_permutation=None, std=None):
        """Copy an MLP's [(weight, bias)] into the actor (a warm start).

        ``input_permutation[i]`` is where the actor's input ``i`` sits in the
        source network's input (as in export_onnx).
        """
        linears = [layer for layer in self.model.actor if isinstance(layer, nn.Linear)]
        if [tuple(layer.weight.shape) for layer in linears] != [tuple(np.shape(w)) for w, _ in layers]:
            raise ValueError('source network shape %s does not match the actor %s' % (
                [np.shape(w) for w, _ in layers], [tuple(layer.weight.shape) for layer in linears]))
        with torch.no_grad():
            for index, (layer, (weight, bias)) in enumerate(zip(linears, layers)):
                weight = torch.as_tensor(np.asarray(weight, dtype=np.float32))
                if index == 0 and input_permutation is not None:
                    weight = weight[:, torch.as_tensor(list(input_permutation), dtype=torch.long)]
                layer.weight.copy_(weight)
                layer.bias.copy_(torch.as_tensor(np.asarray(bias, dtype=np.float32)))
            if std is not None:
                self.model.log_std.fill_(float(np.log(std)))

    def freeze_actor(self, frozen):
        """Critic warm-up: the actor and its noise stay fixed while the value function learns."""
        for parameter in list(self.model.actor.parameters()) + [self.model.log_std]:
            parameter.requires_grad_(not frozen)
            if frozen:
                parameter.grad = None

    def save(self, path, **extra):
        torch.save(dict(model=self.model.state_dict(), optimizer=self.optimizer.state_dict(),
                        lr=self.lr, **extra), path)

    def load(self, path, widen=False, history=1):
        """Resume a checkpoint. ``widen``: a checkpoint with fewer inputs gets
        zero weights (and an identity normaliser) on the new, trailing ones,
        so it acts as before; its optimizer state is then dropped. With a
        ``history``, the older observations get the newest one's normaliser."""
        data = torch.load(path, map_location=self.device, weights_only=False)
        state = data['model']
        width = int(self.model.norm.mean.shape[0])
        old = int(state['norm.mean'].shape[0])
        new_extra = self.model.norm_extra is not None and 'norm_extra.mean' not in state
        widened = widen and (old < width or new_extra)
        if widened:
            state = dict(state)
            pad = width - old
            if history > 1 and old * history == width:
                state['norm.mean'] = state['norm.mean'].repeat(history)
                state['norm.var'] = state['norm.var'].repeat(history)
            else:
                state['norm.mean'] = torch.cat([state['norm.mean'], state['norm.mean'].new_zeros(pad)])
                state['norm.var'] = torch.cat([state['norm.var'], state['norm.var'].new_ones(pad)])
            fresh = self.model.state_dict()
            state.update({key: value for key, value in fresh.items()
                          if new_extra and key.startswith('norm_extra.')})
            for key in ('actor.0.weight', 'critic.0.weight'):
                weight = state[key]
                pad = fresh[key].shape[1] - weight.shape[1]
                state[key] = torch.cat([weight, weight.new_zeros(weight.shape[0], pad)], dim=1)
        self.model.load_state_dict(state)
        if 'optimizer' in data and not widened:
            self.optimizer.load_state_dict(data['optimizer'])
        self.lr = float(data.get('lr', self.lr))
        return data


# --- ONNX MLP import without the onnx package ---------------------------------
def _read_varint(data, index):
    value = shift = 0
    while True:
        byte = data[index]
        index += 1
        value |= (byte & 0x7F) << shift
        shift += 7
        if byte < 0x80:
            return value, index


def _fields(data):
    index = 0
    while index < len(data):
        key, index = _read_varint(data, index)
        number, wire = key >> 3, key & 7
        if wire == 0:
            value, index = _read_varint(data, index)
        elif wire == 2:
            size, index = _read_varint(data, index)
            value, index = data[index:index + size], index + size
        elif wire == 5:
            value, index = data[index:index + 4], index + 4
        elif wire == 1:
            value, index = data[index:index + 8], index + 8
        else:
            raise ValueError('unsupported protobuf wire type %d' % wire)
        yield number, wire, value


def read_onnx_mlp(path):
    """[(weight [out, in], bias)] of a Gemm/Elu chain ONNX (an rsl_rl/legged-train actor)."""
    data = open(path, 'rb').read()
    graph = next(value for number, _, value in _fields(data) if number == 7)
    tensors, gemms = {}, []
    for number, _, value in _fields(graph):
        if number == 5:                                   # initializer (TensorProto)
            dims, name, raw = [], None, None
            for field, wire, item in _fields(value):
                if field == 1:
                    if wire == 2:
                        j = 0
                        while j < len(item):
                            dim, j = _read_varint(item, j)
                            dims.append(dim)
                    else:
                        dims.append(item)
                elif field == 2 and item != 1:
                    raise ValueError('only float tensors are supported')
                elif field == 8:
                    name = item.decode()
                elif field == 9:
                    raw = item
            if raw is None:
                raise ValueError('tensor %s has no raw data' % name)
            tensors[name] = np.frombuffer(raw, dtype='<f4').reshape(dims).copy()
        elif number == 1:                                 # node
            parts = list(_fields(value))
            op = next(item.decode() for field, _, item in parts if field == 4)
            inputs = [item.decode() for field, _, item in parts if field == 1]
            attributes = {}
            for field, _, item in parts:
                if field == 5:
                    attribute = dict((f, v) for f, _, v in _fields(item))
                    attributes[attribute[1].decode()] = attribute.get(3, attribute.get(2))
            if op == 'Gemm':
                if attributes.get('transB', 0) != 1 or attributes.get('transA', 0):
                    raise ValueError('expected Gemm(transB=1), the torch Linear export')
                gemms.append((inputs[1], inputs[2]))
            elif op not in ('Elu',):
                raise ValueError('unsupported node %s (an MLP of Gemm/Elu is expected)' % op)
    return [(tensors[w], tensors[b]) for w, b in gemms]


# --- ONNX export without the onnx package ------------------------------------
def _varint(value):
    out = bytearray()
    while True:
        byte = value & 0x7F
        value >>= 7
        if value:
            out.append(byte | 0x80)
        else:
            out.append(byte)
            return bytes(out)


def _field(number, wire, payload):
    key = _varint((number << 3) | wire)
    if wire == 0:
        return key + _varint(payload)
    if wire == 5:
        return key + payload
    return key + _varint(len(payload)) + payload


def _string(number, text):
    return _field(number, 2, text.encode())


def _tensor(name, array):
    array = np.ascontiguousarray(array, dtype='<f4')
    body = b''.join(_field(1, 0, int(d)) for d in array.shape)
    body += _field(2, 0, 1)                       # FLOAT
    body += _string(8, name) + _field(9, 2, array.tobytes())
    return body


def _value_info(name, width):
    dims = _field(1, 2, _string(2, 'batch')) + _field(1, 2, _field(1, 0, width))
    tensor_type = _field(1, 0, 1) + _field(2, 2, dims)
    return _string(1, name) + _field(2, 2, _field(1, 2, tensor_type))


def _node(op, inputs, outputs, name, attributes=b''):
    body = b''.join(_string(1, i) for i in inputs) + b''.join(_string(2, o) for o in outputs)
    return body + _string(3, name) + _string(4, op) + attributes


def export_onnx(model, path, input_name='obs', output_name='actions', input_permutation=None):
    """Deterministic actor (normalisation folded in) as an ONNX model.

    ``input_permutation[i]`` is where the actor's input ``i`` sits in the
    exported model's input (a deployment observation order); the first
    layer's columns are moved there, so no extra graph node is needed.
    """
    linears = [layer for layer in model.actor if isinstance(layer, nn.Linear)]
    with torch.no_grad():
        std = torch.sqrt(model.norm.var + 1e-8)
        mean = model.norm.mean
        weights = [layer.weight.detach().clone() for layer in linears]
        biases = [layer.bias.detach().clone() for layer in linears]
        # W ((x - m) / s) + b  ==  (W / s) x + (b - W (m / s))
        biases[0] = biases[0] - weights[0] @ (mean / std)
        weights[0] = weights[0] / std
        if input_permutation is not None:
            order = torch.as_tensor(list(input_permutation), dtype=torch.long)
            if sorted(order.tolist()) != list(range(weights[0].shape[1])):
                raise ValueError('input_permutation must be a permutation of the actor inputs')
            moved = torch.empty_like(weights[0])
            moved[:, order] = weights[0]
            weights[0] = moved
    nodes, initializers, current = b'', b'', input_name
    for index, (weight, bias) in enumerate(zip(weights, biases)):
        out = output_name if index == len(weights) - 1 else 'h%d' % index
        initializers += _field(5, 2, _tensor('W%d' % index, weight.cpu().numpy()))
        initializers += _field(5, 2, _tensor('b%d' % index, bias.cpu().numpy()))
        trans_b = _string(1, 'transB') + _field(3, 0, 1) + _field(20, 0, 2)   # INT
        gemm_out = out if index == len(weights) - 1 else 'g%d' % index
        nodes += _field(1, 2, _node('Gemm', [current, 'W%d' % index, 'b%d' % index], [gemm_out],
                                    'gemm%d' % index, _field(5, 2, trans_b)))
        if index < len(weights) - 1:
            alpha = _string(1, 'alpha') + _field(2, 5, struct.pack('<f', 1.0)) + _field(20, 0, 1)  # FLOAT
            nodes += _field(1, 2, _node('Elu', [gemm_out], [out], 'elu%d' % index, _field(5, 2, alpha)))
        current = out
    graph = nodes + _string(2, 'robot_lab_legged_policy') + initializers
    graph += _field(11, 2, _value_info(input_name, weights[0].shape[1]))
    graph += _field(12, 2, _value_info(output_name, weights[-1].shape[0]))
    opset = _string(1, '') + _field(2, 0, 13)
    model_bytes = _field(1, 0, 8) + _string(2, 'robot_lab_adapter.ppo') + _field(7, 2, graph) + _field(8, 2, opset)
    with open(path, 'wb') as handle:
        handle.write(model_bytes)
    return path
