"""Per-call cost of the statistical fits the free-roam loop runs (container CPU; the Pi factor is applied in the report)."""
import time, numpy as np, json, sys
from scipy.optimize import linprog
from scipy.stats import mannwhitneyu
rng = np.random.default_rng(1)
def qreg(n, k=4, q=0.95):
    X = np.c_[np.ones(n), rng.uniform(0, 80, (n, k - 1))]; e = rng.gamma(2, 1.5, n)
    c = np.r_[np.zeros(k), q * np.ones(n), (1 - q) * np.ones(n)]
    A = np.hstack([X, np.eye(n), -np.eye(n)])
    return linprog(c, A_eq=A, b_eq=e, bounds=[(0, None)] * (k + 2 * n), method="highs")
out = {}
for n in (50, 150, 450):
    qreg(n); t0 = time.perf_counter(); m = 20
    for _ in range(m): qreg(n)
    out["linprog_qreg_n%d_ms" % n] = round(1000 * (time.perf_counter() - t0) / m, 2)
a, b = rng.normal(0, 1, 150), rng.normal(0, 1, 300)
mannwhitneyu(a, b); t0 = time.perf_counter()
for _ in range(200): mannwhitneyu(a, b, alternative="two-sided")
out["mannwhitneyu_150v300_ms"] = round(1000 * (time.perf_counter() - t0) / 200, 3)
print(json.dumps(out))
