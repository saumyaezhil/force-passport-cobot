import numpy as np

DT = 0.05
TRAVEL = 0.006
FORCE_CAP = 50.0
NOISE = 0.5
MASS = 0.5
LAG = 0.5
DAMAGE_FACTOR = 2.2


def sample_joint(rng, cv=0.30, br_sd=0.08, p_seized=0.15):
    tight = 20 * np.exp(rng.normal(0, np.sqrt(np.log(1 + cv ** 2))))
    br = rng.normal(1.20, br_sd)
    asm = tight + rng.normal(0, NOISE)
    rem = tight * br
    seized = rng.random() < p_seized
    if seized:
        rem = rem * rng.uniform(1.3, 3.0)
    return dict(tight=float(tight), asm=float(asm), rem=float(rem), seized=bool(seized))


def calibrate():
    rng = np.random.default_rng(12345)
    t = 20 * np.exp(rng.normal(0, np.sqrt(np.log(1 + 0.3 ** 2)), 4000))
    br = rng.normal(1.20, 0.08, 4000)
    a = t + rng.normal(0, NOISE, 4000)
    r = t * br + rng.normal(0, NOISE, 4000)
    ratio = (a @ r) / (a @ a)
    return ratio, np.quantile(r / (ratio * a), 0.99), np.quantile(r, 0.99)


RATIO, MARGIN, FIXED = calibrate()


def force_limit(joint, limit_mode):
    if limit_mode == 'passport':
        return min(MARGIN * RATIO * joint['asm'], FORCE_CAP)
    return min(FIXED, FORCE_CAP)


class RampController:
    def __init__(self, limit, step=1.0, abort_frac=0.93):
        self.limit = limit
        self.step = step
        self.abort_frac = abort_frac
        self.Fc = 0.0

    def act(self, F_meas, x):
        if x > 0.05e-3:
            return self.Fc, False
        if F_meas >= self.abort_frac * self.limit:
            return 0.0, True
        self.Fc = min(self.Fc + self.step, 60.0)
        return self.Fc, False


def classify(peak, limit, joint, removed, aborted, timeout):
    damage = peak > DAMAGE_FACTOR * joint['tight']
    return dict(success=int(removed and not damage and peak <= limit), damage=int(damage),
                violate=int(peak > limit), abort=int(aborted), timeout=int(timeout), seized=int(joint['seized']),
                peak_N=round(float(peak), 2), limit_N=round(float(limit), 2))
