"""Associate a downward return with a surveyed pad using DGNSS-only evidence."""

from dataclasses import dataclass

import numpy as np

from evtol_targeting.flight_profile import compile_profile


def surveyed_pad(config, landing):
    explicit = landing.get('pad_xy_enu_m')
    if explicit is not None:
        return np.asarray(explicit, dtype=float)
    mission = config.get('mission', {})
    points = mission.get('waypoints_enu_m', [])
    if mission.get('mode') == 'profile':
        route = compile_profile(mission['profile'], mission.get('profile_speed_cap_mps', 30.),
                                mission.get('profile_acceleration_cap_mps2', 5.))
        points = route['waypoints_enu_m']
    if not points:
        return None
    touchdown = np.asarray(points[-1], dtype=float)
    if touchdown.shape != (3,) or not np.isfinite(touchdown).all():
        return None
    if abs(touchdown[2] - landing['plane_z_enu_m']) > .15:
        return None
    return touchdown[:2]


@dataclass(frozen=True)
class DifferentialPosition:
    position: np.ndarray
    sigma: np.ndarray


class LandingReference:
    """A bounded history of direct differential fixes, independent of every fusion update."""

    def __init__(self):
        self.fixes = {}

    def clear(self):
        self.fixes.clear()

    def add(self, stamp, fix):
        self.fixes.setdefault(stamp, self.quality_fix(fix))
        while len(self.fixes) > 160:
            del self.fixes[min(self.fixes)]

    @staticmethod
    def quality_fix(fix):
        if fix is None:
            return None
        position, covariance = np.asarray(fix[0]), np.asarray(fix[1])
        if (position.shape != (3,) or covariance.shape != (3, 3)
                or not np.isfinite(position).all() or not np.isfinite(covariance).all()
                or not np.allclose(covariance, covariance.T)
                or np.linalg.eigvalsh(covariance)[0] <= 0):
            return None
        # Use the worst horizontal eigenvalue as the bound in any direction.
        horizontal = np.sqrt(np.linalg.eigvalsh(covariance[:2, :2])[-1])
        vertical = np.sqrt(covariance[2, 2])
        if horizontal > 5. or vertical > 5.:
            return None
        return DifferentialPosition(position.copy(), np.maximum([horizontal, horizontal, vertical], .025))

    def estimate(self, stamp):
        epochs = sorted(t for t in self.fixes if t <= stamp)
        if not epochs or stamp - epochs[-1] > 220_000_000:
            return None, 'stale_dgnss'
        samples = []
        for t in reversed(epochs):
            fix = self.fixes[t]
            if stamp - t > 8_000_000_000 or fix is None:
                break
            if samples and samples[-1][0] - t < 70_000_000:
                continue
            if samples and samples[-1][0] - t > 450_000_000:
                break
            samples.append((t, fix))
        if not samples:
            return None, 'unreliable_dgnss'
        if len(samples) < 3 or samples[0][0] - samples[-1][0] < 140_000_000:
            return None, 'insufficient_dgnss'
        times = np.array([(t-stamp)*1e-9 for t, _ in samples])
        positions = np.array([fix.position for _, fix in samples])
        sigmas = np.array([fix.sigma for _, fix in samples])
        design = np.column_stack((np.ones(len(times)), times))
        position = np.empty(3)
        velocity = np.empty(3)
        uncertainty = np.empty(3)
        for axis in range(3):
            fitted = fit_terminal_motion(design, positions[:, axis], sigmas[:, axis])
            if fitted is None:
                return None, 'inconsistent_dgnss'
            position[axis], velocity[axis], uncertainty[axis] = fitted
        if abs(velocity[2]) > 3. or np.linalg.norm(velocity[:2]) > 3.:
            return None, 'inconsistent_dgnss'
        # The explicit systematic floor keeps a fitted time series from
        # claiming arbitrarily precise absolute height or horizontal position.
        sigma = np.hypot(uncertainty, [.10, .10, .12]) + .225 * times[0] ** 2
        if np.max(sigma[:2]) > .45 or sigma[2] > .35:
            return None, 'uncertain_dgnss_prediction'
        sigma[:2] = np.max(sigma[:2])
        return DifferentialPosition(position, sigma), 'ready'


def fit_terminal_motion(design, values, sigmas):
    """Fit a causal constant-velocity model and test observable curvature."""
    inverse_variance = 1. / sigmas ** 2
    weights = inverse_variance
    for _ in range(3):
        whiten = np.sqrt(weights)
        result = np.linalg.lstsq(design * whiten[:, None], values * whiten, rcond=None)[0]
        residual = (values - design @ result) / sigmas
        weights = inverse_variance * np.minimum(1., 1.6 / np.maximum(np.abs(residual), 1e-9))
    if np.count_nonzero(np.abs(residual) > 3.) > .18 * len(values):
        return None
    normalized = np.clip(residual, -3., 3.)
    empirical = max(1., (normalized @ normalized) / max(1, len(values)-2))
    # Varying receiver errors can be temporally correlated. Increase the
    # time-fit covariance when residuals show positive lag-one correlation.
    if len(values) >= 12:
        energy = np.linalg.norm(normalized[:-1]) * np.linalg.norm(normalized[1:])
        lag_one = normalized[:-1] @ normalized[1:] / max(energy, 1e-9)
        rho = np.clip(lag_one, 0., .75)
        empirical *= (1. + rho) / (1. - rho)
    covariance = np.linalg.inv((design.T * weights) @ design) * empirical
    deviation = np.sqrt(covariance[0, 0])
    times = design[:, 1]
    if len(values) >= 10 and np.ptp(times) >= 1.2:
        curved = np.column_stack((design, .5 * times ** 2))
        curved_cov = np.linalg.inv((curved.T * weights) @ curved)
        curve = curved_cov @ ((curved.T * weights) @ values)
        acceleration_uncertainty = np.sqrt(curved_cov[2, 2] * empirical)
        if (abs(curve[2]) > .45 + 2 * acceleration_uncertainty
                or abs(curve[0] - result[0]) > .12 + 2 * deviation):
            return None
    return result[0], result[1], deviation


@dataclass(frozen=True)
class LandingHeight:
    plane_z: float
    pad_xy: np.ndarray
    body_point: np.ndarray
    variance: float
    max_agl: float
    reference: DifferentialPosition

    def association(self, attitude, gnss_lever):
        body = self.reference.position - attitude @ gnss_lever
        surface = body + attitude @ self.body_point
        horizontal = max(np.linalg.norm(body[:2] - self.pad_xy),
                         np.linalg.norm(surface[:2] - self.pad_xy))
        if horizontal + self.reference.sigma[0] > 1.:
            return 'outside_surveyed_pad'
        if abs(surface[2] - self.plane_z) + self.reference.sigma[2] > .35:
            return 'pad_height_disagreement'
        return 'associated'
