"""Short-baseline, code-only differential GNSS simulation and estimation."""

from dataclasses import dataclass

import numpy as np

from .gnss_model import GnssRawSimulator, enu_to_ecef_matrix, geodetic_to_ecef


@dataclass(frozen=True)
class DifferentialCode:
    prn: int
    satellite_enu_m: np.ndarray
    base_pseudorange_m: float
    rover_pseudorange_m: float
    residual_sigma_m: float


@dataclass(frozen=True)
class DifferentialSolution:
    position_enu_m: np.ndarray
    clock_difference_m: float
    covariance_enu_m2: np.ndarray


class DifferentialGnssSimulator:
    """Both receivers observe the same satellites at the same simulation epoch."""

    def __init__(self, base_geodetic, settings, *, mode=None):
        self.base_geodetic = tuple(base_geodetic)
        latitude, longitude, _ = base_geodetic
        self.settings = settings
        self.base_ecef_m = geodetic_to_ecef(*base_geodetic)
        self.rotation = enu_to_ecef_matrix(latitude, longitude)
        sky = GnssRawSimulator(latitude, longitude, self.base_ecef_m, settings)
        self.prns = [satellite.prn for satellite in sky.satellites]
        self.positions = np.array([satellite.position_ecef_m - self.base_ecef_m
                                   for satellite in sky.satellites]).reshape(-1, 3)
        self.velocities = np.array([satellite.velocity_ecef_mps
                                    for satellite in sky.satellites]).reshape(-1, 3)
        common_seed, base_seed, rover_seed = np.random.SeedSequence(
            [int(settings['random_seed']), 0x44474e53]).spawn(3)
        self.common_rng = np.random.default_rng(common_seed)
        self.base_rng = np.random.default_rng(base_seed)
        self.rover_rng = np.random.default_rng(rover_seed)
        nominal_clock = sky.light_speed_mps * float(settings['receiver_clock_bias_s'])
        self.base_clock = nominal_clock + self.base_rng.normal(0., 10.)
        self.rover_clock = nominal_clock + self.rover_rng.normal(0., 10.)
        self.base_clock_drift = self.base_rng.normal(0., .03)
        self.rover_clock_drift = self.rover_rng.normal(0., .03)
        scale = settings.get('differential_noise_scale_by_mode', {}).get(mode, .5)
        self.residual_sigma_m = float(scale) * float(settings['pseudorange_sigma_m'])
        if not np.isfinite(self.residual_sigma_m) or self.residual_sigma_m <= 0.:
            raise ValueError('Differential GNSS code sigma must be positive')
        self.receiver_sigma_m = self.residual_sigma_m / np.sqrt(2.)
        self.shared_error_m = self.common_rng.normal(0., 3., len(self.prns))
        self.first_ns = self.last_ns = None

    def simulate_epoch(self, timestamp_ns, rover_geodetic):
        if self.last_ns is not None:
            dt_s = (timestamp_ns - self.last_ns) * 1e-9
            if dt_s <= 0.:
                raise ValueError('Differential GNSS acquisition timestamps must increase')
            # Short-baseline satellite and atmosphere errors are shared by the receivers.
            decay = np.exp(-dt_s / 60.)
            innovation = np.sqrt(-np.expm1(-2. * dt_s / 60.))
            self.shared_error_m = (decay * self.shared_error_m +
                                   innovation * self.common_rng.normal(0., 3., len(self.prns)))
        else:
            self.first_ns = timestamp_ns
        self.last_ns = timestamp_ns
        elapsed_s = (timestamp_ns - self.first_ns) * 1e-9
        # The synthetic constellation uses local linear orbital motion over the session.
        satellites_enu = (self.positions + elapsed_s * self.velocities) @ self.rotation
        rover_enu = (geodetic_to_ecef(*rover_geodetic) - self.base_ecef_m) @ self.rotation
        base_ranges, base_visible = self._receive(satellites_enu, self.base_rng,
            self.base_clock + elapsed_s * self.base_clock_drift)
        rover_ranges, rover_visible = self._receive(satellites_enu - rover_enu, self.rover_rng,
            self.rover_clock + elapsed_s * self.rover_clock_drift)
        return [DifferentialCode(self.prns[i], satellites_enu[i], float(base_ranges[i]),
                                 float(rover_ranges[i]), self.residual_sigma_m)
                for i in np.flatnonzero(base_visible & rover_visible)]

    def _receive(self, vectors, rng, clock_m):
        ranges_m = np.linalg.norm(vectors, axis=1)
        sine_elevation = np.divide(vectors[:, 2], ranges_m, out=np.zeros_like(ranges_m), where=ranges_m > 0.)
        snr_dbhz = (float(self.settings['snr_base_dbhz']) +
                    float(self.settings['snr_elevation_gain_db']) * sine_elevation +
                    rng.normal(0., float(self.settings['snr_sigma_dbhz']), len(self.prns)))
        min_sine_elevation = np.sin(np.deg2rad(float(self.settings['elevation_mask_deg'])))
        min_snr_dbhz = max(30., float(self.settings['snr_min_dbhz']))
        visible = (sine_elevation >= min_sine_elevation) & (snr_dbhz >= min_snr_dbhz)
        return (ranges_m + clock_m + self.shared_error_m +
                rng.normal(0., self.receiver_sigma_m, len(self.prns))), visible


def _fit(satellites, differences, sigma):
    estimate = np.zeros(4)
    base_ranges = np.linalg.norm(satellites, axis=1)
    for _ in range(10):
        to_satellites = satellites - estimate[:3]
        rover_ranges = np.linalg.norm(to_satellites, axis=1)
        if np.any(rover_ranges < 1.):
            return None
        geometry = np.column_stack((-to_satellites / rover_ranges[:, None], np.ones(len(satellites))))
        whitened = geometry / sigma[:, None]
        residuals = (differences - (rover_ranges - base_ranges) - estimate[3]) / sigma
        update, _, rank, singular = np.linalg.lstsq(whitened, residuals, rcond=None)
        if rank != 4 or singular[0] > 100. * singular[-1]:
            return None
        estimate += update
        if np.linalg.norm(update) < 1e-5:
            residuals -= whitened @ update
            normalized_chi_square = float(residuals @ residuals) / (len(satellites) - 4)
            return estimate, whitened, normalized_chi_square
    return None


def solve_differential(codes):
    """Estimate rover ENU and receiver-clock difference from same-epoch paired code."""
    usable = [code for code in codes if code.prn > 0 and code.residual_sigma_m > 0.
              and np.shape(code.satellite_enu_m) == (3,) and np.isfinite(code.satellite_enu_m).all()
              and np.isfinite([code.rover_pseudorange_m, code.base_pseudorange_m,
                               code.residual_sigma_m]).all()
              and min(code.rover_pseudorange_m, code.base_pseudorange_m) > 0.]
    count = len(usable)
    if count < 5 or len({code.prn for code in usable}) != count:
        return None
    satellites = np.array([code.satellite_enu_m for code in usable])
    differences = np.array([code.rover_pseudorange_m - code.base_pseudorange_m for code in usable])
    sigma = np.array([code.residual_sigma_m for code in usable])
    fit = _fit(satellites, differences, sigma)
    if fit is None:
        return None
    # A gross-code residual can consume one satellite's redundancy. Never
    # retry on four satellites, which would leave no consistency check.
    max_reduced_chi_square = 9.
    if fit[2] > max_reduced_chi_square and count > 5:
        candidates = []
        for index in range(count):
            subset = np.arange(count) != index
            candidate = _fit(satellites[subset], differences[subset], sigma[subset])
            if candidate is not None:
                candidates.append(candidate)
        if candidates:
            fit = min(candidates, key=lambda candidate: candidate[2])
    estimate, geometry, reduced_chi_square = fit
    if not np.isfinite(estimate).all() or reduced_chi_square > max_reduced_chi_square:
        return None
    pseudo_inverse = np.linalg.pinv(geometry)
    covariance = (pseudo_inverse @ pseudo_inverse.T) * max(1., reduced_chi_square)
    return DifferentialSolution(estimate[:3], float(estimate[3]), covariance[:3, :3])
