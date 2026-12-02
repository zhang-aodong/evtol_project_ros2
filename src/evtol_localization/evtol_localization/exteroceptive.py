"""CPU front ends for metric LiDAR motion, monocular direction and surface height."""

import cv2
import numpy as np

from .absolute import exp_rotation, log_rotation


def _voxel_cloud(points, size=.12, limit=1300):
    valid = np.isfinite(points).all(axis=1)
    points = points[valid]
    ranges = np.linalg.norm(points, axis=1)
    points = points[(ranges > .15) & (ranges < 35.)]
    _, indexes = np.unique(np.floor(points / size).astype(np.int32), axis=0, return_index=True)
    if len(indexes) > limit:
        indexes = indexes[np.linspace(0, len(indexes)-1, limit, dtype=int)]
    return np.ascontiguousarray(points[indexes], dtype=np.float32)


def register_lidar(previous, current, position, rotation):
    """Point-to-plane registration mapping current body points into the previous body."""
    target, source = _voxel_cloud(previous), _voxel_cloud(current)
    if min(len(target), len(source)) < 60:
        return None, 'too_few_points'
    index = cv2.flann_Index(target, {"algorithm": 1, "trees": 4})
    neighbors, distances = index.knnSearch(target, 10, params={"checks": 32})
    neighborhoods = target[neighbors].astype(float)
    centered = neighborhoods - neighborhoods.mean(axis=1, keepdims=True)
    values, vectors = np.linalg.eigh(centered.transpose(0, 2, 1) @ centered)
    normals = vectors[:, :, 0]
    usable = ((values[:, 0] < .12 * values[:, 1]) & (values[:, 1] > .01)
              & (distances[:, -1] < 1.2 ** 2))
    if np.count_nonzero(usable) < 50:
        return None, 'too_few_normals'
    initial_position, initial_rotation = position.copy(), rotation.copy()
    for iteration in range(16):
        rotated = source @ rotation.T
        transformed = rotated + position
        closest, distances = index.knnSearch(np.ascontiguousarray(transformed, np.float32),
                                             1, params={"checks": 32})
        closest = closest[:, 0]
        nearby = (distances[:, 0] < .65 ** 2) & usable[closest]
        if np.count_nonzero(nearby) < max(45, .35 * len(source)):
            return None, 'overlap'
        normals_used = normals[closest[nearby]]
        differences = transformed[nearby] - target[closest[nearby]]
        error = np.einsum('ij,ij->i', normals_used, differences)
        inliers = np.abs(error) < .28
        if np.count_nonzero(inliers) < max(45, .35 * len(source)):
            return None, 'overlap'
        error, normals_used = error[inliers], normals_used[inliers]
        rotation_jacobian = np.cross(rotated[nearby][inliers], normals_used)
        h = np.column_stack((normals_used, rotation_jacobian))
        weights = np.minimum(1., .08 / np.maximum(np.abs(error), .001))
        information = (h.T * weights) @ h
        # Normalize metres and radians to identify observable directions.
        # A lone plane can still constrain perpendicular motion and tilt.
        scale = max(1., np.median(np.linalg.norm(rotated[nearby][inliers], axis=1)))
        normalizer = np.array([1., 1., 1., scale, scale, scale])
        eigenvalues, axes = np.linalg.eigh(information / np.outer(normalizer, normalizer))
        retained = eigenvalues > max(1e-9, .003 * eigenvalues[-1])
        if np.count_nonzero(retained) < 2:
            return None, 'degenerate_geometry'
        basis = axes[:, retained]
        precision = eigenvalues[retained]
        gradient = ((h.T * weights) @ error) / normalizer
        delta = -(basis @ ((basis.T @ gradient) / precision)) / normalizer
        if np.linalg.norm(delta[:3]) < .002 and np.linalg.norm(delta[3:]) < .001:
            break
        if iteration == 15:
            return None, 'not_converged'
        position = position + delta[:3]
        rotation = exp_rotation(delta[3:]) @ rotation
    rms = np.sqrt(np.mean(error ** 2))
    if (rms > .1 or np.linalg.norm(position - initial_position) > .65
            or np.linalg.norm(log_rotation(rotation @ initial_rotation.T)) > .25):
        return None, 'registration_quality'
    coverage = len(error) / len(source)
    # Preserve only the fitted information, with floors for voxelization,
    # scan sampling and correspondence correlation.
    floors = np.diag(np.array([.08] * 3 + [.035] * 3) ** 2)
    projection = basis.T * normalizer
    covariance = (projection @ floors @ projection.T
                  + np.diag(max(.03, rms) ** 2 / precision)) / coverage
    reason = 'accepted' if len(precision) == 6 else 'accepted_partial'
    return (position, rotation, covariance, projection), reason


def camera_direction(previous, current, previous_calibration, current_calibration):
    """Measure current-minus-previous optical-centre direction in the current optical frame."""
    if previous.shape != current.shape:
        return None, 'image_shape_changed'
    features = cv2.goodFeaturesToTrack(previous, 400, .01, 8)
    if features is None or len(features) < 30:
        return None, 'few_features'
    parameters = {"winSize": (21, 21), "maxLevel": 3}
    moved, forward, _ = cv2.calcOpticalFlowPyrLK(previous, current, features, None, **parameters)
    if moved is None:
        return None, 'no_tracks'
    back, backward, _ = cv2.calcOpticalFlowPyrLK(current, previous, moved, None, **parameters)
    if back is None:
        return None, 'no_tracks'
    points1, points2 = features[:, 0], moved[:, 0]
    valid = (forward[:, 0].astype(bool) & backward[:, 0].astype(bool)
             & (np.linalg.norm(points1 - back[:, 0], axis=1) < 1.))
    if np.count_nonzero(valid) < 30:
        return None, 'few_tracks'
    if np.median(np.linalg.norm(points2[valid] - points1[valid], axis=1)) < 1.:
        return None, 'low_parallax'
    bearings1 = previous_calibration.bearings(points1[valid], previous.shape)
    bearings2 = current_calibration.bearings(points2[valid], current.shape)
    focal = current.shape[1] * current_calibration.k[0, 0] / current_calibration.width
    xy1, xy2 = bearings1[:, :2].copy(), bearings2[:, :2].copy()
    essential, mask = cv2.findEssentialMat(xy1, xy2, np.eye(3), method=cv2.RANSAC,
                                          prob=.999, threshold=1.25 / focal)
    if essential is None or essential.shape != (3, 3):
        return None, 'essential_matrix'
    count, rotation, translation, valid_pose, _ = cv2.recoverPose(
        essential, xy1, xy2, np.eye(3), distanceThresh=100., mask=mask)
    if count < max(28, .55 * len(xy1)):
        return None, 'cheirality'
    keep = valid_pose.ravel() != 0
    rotated = bearings1[keep] @ rotation.T
    current_rays = bearings2[keep]
    angles = np.arctan2(np.linalg.norm(np.cross(rotated, current_rays), axis=1),
                        np.einsum('ij,ij->i', rotated, current_rays))
    parallax = np.median(angles)
    if not np.isfinite(parallax) or parallax < .018:
        return None, 'low_parallax'
    span = np.ptp(points1[valid][keep], axis=0)
    if np.any(span < .28 * np.array(current.shape[::-1])):
        return None, 'limited_image_coverage'
    magnitude = np.linalg.norm(translation)
    if not np.isfinite(magnitude) or magnitude < 1e-9:
        return None, 'essential_matrix'
    direction = -translation[:, 0] / magnitude
    sigma = float(np.clip(.05 * np.sqrt(len(xy1) / count) * (.045 / parallax), .04, .20))
    return (direction, sigma), 'accepted'


def landing_surface(points, attitude, max_agl):
    """Find a supported near-horizontal patch in the downward scan cone."""
    points = points[np.isfinite(points).all(axis=1)]
    local = points @ attitude.T
    horizontal = np.linalg.norm(local[:, :2], axis=1)
    down = -local[:, 2]
    candidate = (down > .06) & (down <= max_agl) & (horizontal < .72 * down)
    local, points = local[candidate], points[candidate]
    if len(local) < 24:
        return None, 'few_downward_returns'
    levels = local[:, 2]
    close = np.abs(levels - np.median(levels)) < .12
    if np.count_nonzero(close) < max(24, .75 * len(local)):
        return None, 'multiple_surfaces'
    patch = local[close]
    centroid = patch.mean(axis=0)
    centered = patch - centroid
    values, axes = np.linalg.eigh(centered.T @ centered / len(centered))
    if (values[1] < .006 or abs(axes[2, 0]) < .98
            or np.sqrt(max(0., values[0])) > .06):
        return None, 'unreliable_surface'
    if np.linalg.norm(centroid[:2]) > .30:
        return None, 'surface_not_under_vehicle'
    return (points[close].mean(axis=0), float(np.std(patch[:, 2]))), 'accepted'
