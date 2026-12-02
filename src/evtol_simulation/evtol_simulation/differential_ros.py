"""ROS 2 conversion for live differential GNSS and raw-observation replay."""

import argparse

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, NavSatStatus
from evtol_sim_interfaces.msg import DifferentialGnssObservations

from .differential_gnss import DifferentialCode, solve_differential
from .fix_error import displace_fix
from .gnss_model import enu_to_ecef_matrix


def differential_fix(epoch):
    fix = NavSatFix(header=epoch.header, latitude=float('nan'), longitude=float('nan'),
                    altitude=float('nan'))
    fix.status.status = NavSatStatus.STATUS_NO_FIX
    fix.status.service = NavSatStatus.SERVICE_GPS
    base = (epoch.base_latitude_deg, epoch.base_longitude_deg, epoch.base_altitude_m)
    if not np.isfinite(base).all() or abs(base[0]) > 90. or abs(base[1]) > 180.:
        return fix
    solution = solve_differential([
        DifferentialCode(obs.prn, np.array([obs.satellite_enu_m.x, obs.satellite_enu_m.y,
                                            obs.satellite_enu_m.z]),
                         obs.base_pseudorange_m, obs.rover_pseudorange_m, obs.residual_sigma_m)
        for obs in epoch.observations
    ])
    if solution is not None:
        fix.latitude, fix.longitude, fix.altitude = displace_fix(*base, solution.position_enu_m)
        rotation = enu_to_ecef_matrix(fix.latitude, fix.longitude).T @ enu_to_ecef_matrix(*base[:2])
        fix.position_covariance = (rotation @ solution.covariance_enu_m2 @ rotation.T).ravel().tolist()
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_KNOWN
        fix.status.status = NavSatStatus.STATUS_GBAS_FIX
    return fix


class DifferentialGnssSolverNode(Node):
    """Regenerate fixes while playing raw paired observations only."""

    def __init__(self, namespace):
        super().__init__('differential_gnss_solver')
        prefix = '/' + namespace.strip('/') + '/gnss/'
        self.fix = self.create_publisher(NavSatFix, prefix + 'differential_fix', qos_profile_sensor_data)
        self.create_subscription(DifferentialGnssObservations, prefix + 'differential_observations',
                                 self.on_observations, qos_profile_sensor_data)

    def on_observations(self, epoch):
        self.fix.publish(differential_fix(epoch))


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--namespace', default='drone1')
    options, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = DifferentialGnssSolverNode(options.namespace)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
