import sys
sys.path.insert(0, sys.argv[1])
import numpy as np, cityimage_calibrate as c
r = np.random.default_rng(1); x = np.repeat(r.random((60, 3)), 3, axis=0)
y = 2 * x[:, 0] + np.sin(3 * x[:, 1]) * 0.5 + r.normal(0, 0.05, len(x))
print(c.sobol_report(x, y, ["a", "b", "c"], "synthetic", 3).round(3).to_string(index=False))
