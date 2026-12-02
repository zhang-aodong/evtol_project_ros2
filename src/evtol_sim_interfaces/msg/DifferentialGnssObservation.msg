uint16 prn
# Satellite position at this epoch in ENU metres relative to the base antenna.
geometry_msgs/Point satellite_enu_m
float64 base_pseudorange_m
float64 rover_pseudorange_m
# Standard deviation of rover minus base code, including both receivers.
float64 residual_sigma_m
