"""Small, dependency-free PPO (NumPy only): Gaussian MLP policy, value MLP, GAE, Adam, obs normalisation."""
import math
import numpy as np


class MLP:
    def __init__(self, sizes, rng, out_gain=1.0):
        self.W, self.b = [], []
        for i, (a, b) in enumerate(zip(sizes[:-1], sizes[1:])):
            q, _ = np.linalg.qr(rng.normal(size=(max(a, b), min(a, b))))     # orthogonal init
            w = q if a >= b else q.T                                          # shape (a, b)
            w = w * (out_gain if i == len(sizes) - 2 else math.sqrt(2.0))
            self.W.append(np.ascontiguousarray(w, dtype=np.float64)); self.b.append(np.zeros(b))

    def params(self):
        return [p for wb in zip(self.W, self.b) for p in wb]

    def forward(self, x, cache=False):
        hs = [x]
        for i, (W, b) in enumerate(zip(self.W, self.b)):
            x = x @ W + b
            if i < len(self.W) - 1:
                x = np.tanh(x)
            hs.append(x)
        if cache:
            self._hs = hs
        return x

    def backward(self, dout):
        grads = []
        for i in reversed(range(len(self.W))):
            h_in = self._hs[i]
            grads += [dout.sum(0), h_in.T @ dout]                   # (db, dW) reversed below
            if i > 0:
                dout = (dout @ self.W[i].T) * (1.0 - self._hs[i] ** 2)
        grads = grads[::-1]
        return [g for pair in zip(grads[0::2], grads[1::2]) for g in pair]   # [dW0, db0, dW1, db1 ...]


class Adam:
    def __init__(self, params, lr=3e-4, b1=0.9, b2=0.999, eps=1e-8):
        self.p, self.lr, self.b1, self.b2, self.eps, self.t = params, lr, b1, b2, eps, 0
        self.m = [np.zeros_like(x) for x in params]; self.v = [np.zeros_like(x) for x in params]

    def step(self, grads):
        self.t += 1
        for p, g, m, v in zip(self.p, grads, self.m, self.v):
            m *= self.b1; m += (1 - self.b1) * g
            v *= self.b2; v += (1 - self.b2) * g * g
            p -= self.lr * (m / (1 - self.b1 ** self.t)) / (np.sqrt(v / (1 - self.b2 ** self.t)) + self.eps)


class RunningNorm:
    def __init__(self, dim):
        self.mean, self.var, self.n = np.zeros(dim), np.ones(dim), 1e-4

    def update(self, x):
        bm, bv, bn = x.mean(0), x.var(0), len(x)
        d, tot = bm - self.mean, self.n + bn
        self.mean = self.mean + d * bn / tot
        self.var = (self.var * self.n + bv * bn + d ** 2 * self.n * bn / tot) / tot
        self.n = tot

    def __call__(self, x):
        return np.clip((x - self.mean) / np.sqrt(self.var + 1e-8), -10, 10)


class PPO:
    def __init__(self, obs_dim, act_dim, hidden=(128, 128), seed=0, lr=3e-4, gamma=0.99, lam=0.95, clip=0.2,
                 epochs=5, minibatch=512, ent_coef=0.0, vf_coef=0.5, init_log_std=-0.7, max_kl=0.03):
        self.rng = np.random.default_rng(seed)
        self.pi = MLP([obs_dim, *hidden, act_dim], self.rng, out_gain=0.01)
        self.vf = MLP([obs_dim, *hidden, 1], self.rng, out_gain=1.0)
        self.log_std = np.full(act_dim, init_log_std)
        self.norm = RunningNorm(obs_dim)
        self.params = self.pi.params() + [self.log_std] + self.vf.params()
        self.opt = Adam(self.params, lr)
        self.gamma, self.lam, self.clip, self.epochs, self.mb = gamma, lam, clip, epochs, minibatch
        self.ent_coef, self.vf_coef, self.max_kl = ent_coef, vf_coef, max_kl
        self.obs_dim, self.act_dim = obs_dim, act_dim

    # ---- acting
    def act(self, obs, deterministic=False):
        x = self.norm(obs)
        mu = self.pi.forward(x)
        if deterministic:
            return mu, None
        a = mu + np.exp(self.log_std) * self.rng.normal(size=mu.shape)
        return a, self._logp(a, mu)

    def value(self, obs):
        return self.vf.forward(self.norm(obs))[:, 0]

    def _logp(self, a, mu):
        z = (a - mu) / np.exp(self.log_std)
        return -0.5 * (z ** 2).sum(1) - self.log_std.sum() - 0.5 * a.shape[1] * math.log(2 * math.pi)

    # ---- learning
    def gae(self, rew, val, last_val, done):
        T = len(rew)
        adv, last = np.zeros_like(rew), 0.0
        for t in reversed(range(T)):
            nv = last_val if t == T - 1 else val[t + 1]
            nonterm = 1.0 - done[t]
            delta = rew[t] + self.gamma * nv * nonterm - val[t]
            last = delta + self.gamma * self.lam * nonterm * last
            adv[t] = last
        return adv, adv + val

    def update(self, obs, act, logp_old, adv, ret, lr=None):
        if lr is not None:
            self.opt.lr = lr
        n = len(obs)
        x = self.norm(obs)
        stats = {}
        mb = min(self.mb, n)                      # small batches must still train
        for ep in range(self.epochs):
            perm = self.rng.permutation(n)
            kls = []
            for s in range(0, n - mb + 1, mb):
                i = perm[s:s + mb]
                xb, ab, lo, A, R = x[i], act[i], logp_old[i], adv[i], ret[i]
                A = (A - A.mean()) / (A.std() + 1e-8)
                B = len(i)
                mu = self.pi.forward(xb, cache=True)
                std = np.exp(self.log_std)
                logp = self._logp(ab, mu)
                ratio = np.exp(np.clip(logp - lo, -20, 20))
                active = ((A >= 0) & (ratio < 1 + self.clip)) | ((A < 0) & (ratio > 1 - self.clip))
                dlogp = -(A * ratio) * active / B
                z = (ab - mu) / std
                dmu = dlogp[:, None] * z / std
                dlogstd = (dlogp[:, None] * (z ** 2 - 1.0)).sum(0) - self.ent_coef
                g_pi = self.pi.backward(dmu)
                v = self.vf.forward(xb, cache=True)[:, 0]
                g_vf = self.vf.backward((self.vf_coef * (v - R) / B)[:, None])
                grads = g_pi + [dlogstd] + g_vf
                gn = math.sqrt(sum(float((g ** 2).sum()) for g in grads))
                if gn > 0.5:
                    grads = [g * 0.5 / gn for g in grads]
                self.opt.step(grads)
                self.log_std[:] = np.clip(self.log_std, -2.5, 0.5)
                kls.append(float(np.mean(lo - logp)))
                stats = dict(kl=float(np.mean(kls)), vloss=float(np.mean((v - R) ** 2)))
            if np.mean(kls) > self.max_kl:
                break
        return stats

    # ---- save / load
    def save(self, path):
        d = {f"pW{i}": w for i, w in enumerate(self.pi.W)}
        d.update({f"pb{i}": b for i, b in enumerate(self.pi.b)})
        d.update({f"vW{i}": w for i, w in enumerate(self.vf.W)})
        d.update({f"vb{i}": b for i, b in enumerate(self.vf.b)})
        np.savez(path, log_std=self.log_std, mean=self.norm.mean, var=self.norm.var, n=self.norm.n, **d)

    def load(self, path):
        z = np.load(path)
        for i in range(len(self.pi.W)):
            self.pi.W[i][:] = z[f"pW{i}"]; self.pi.b[i][:] = z[f"pb{i}"]
            self.vf.W[i][:] = z[f"vW{i}"]; self.vf.b[i][:] = z[f"vb{i}"]
        self.log_std[:] = z["log_std"]
        self.norm.mean, self.norm.var, self.norm.n = z["mean"], z["var"], float(z["n"])


class Policy:
    """Deterministic inference-only policy loaded from a checkpoint (used by the viewer / exporter)."""

    def __init__(self, path):
        z = np.load(path)
        k = sum(1 for n in z.files if n.startswith("pW"))
        self.W = [z[f"pW{i}"] for i in range(k)]; self.b = [z[f"pb{i}"] for i in range(k)]
        self.mean, self.var = z["mean"], z["var"]

    def __call__(self, obs):
        x = np.clip((obs - self.mean) / np.sqrt(self.var + 1e-8), -10, 10)
        for i, (W, b) in enumerate(zip(self.W, self.b)):
            x = x @ W + b
            if i < len(self.W) - 1:
                x = np.tanh(x)
        return x
