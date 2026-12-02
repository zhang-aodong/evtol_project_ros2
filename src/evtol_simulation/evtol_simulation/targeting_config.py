"""Keep the raw acquisition camera geometry consistent with the perception rig."""
from copy import deepcopy
def configure(simulation,targeting):
    s=targeting.get('surround',{})
    simulation['namespace']=targeting['namespace'];simulation['airsim'].update(targeting['airsim'])
    simulation['localization']=deepcopy(targeting.get('localization',{}))
    buffer_ms = simulation['localization'].get('imu_buffer_ms')
    if buffer_ms is not None:
        if type(buffer_ms) not in (int, float) or not 0 <= buffer_ms <= 500:
            raise ValueError('imu_buffer_ms must be between 0 and 500 ms')
        simulation['imu']['buffer_latency_s'] = buffer_ms / 1000.
    if not s.get('enabled',False):return simulation
    simulation['native_kinematics']=True;simulation['rates']['truth']=float(s.get('state_sample_hz',50.))
    camera=simulation['camera'];primary=s['cameras'][0]
    camera['reorder_window_s']=max(.35,camera.get('reorder_window_s',.2))
    camera.update(name=primary['name'],width=s['width'],height=s['height'],
        horizontal_fov_deg=s['horizontal_fov_deg'],xyz_frd_m=[0.,0.,0.],rpy_deg=primary['rpy_deg'],
        surround_cameras=[v['name'] for v in s['cameras']],surround_record_truth=bool(s.get('record_truth',False)))
    return simulation
