# Shared base/rover measurement epoch and rover antenna frame.
std_msgs/Header header
uint64 sequence
string session_id
bool synthetic
float64 base_latitude_deg
float64 base_longitude_deg
float64 base_altitude_m
DifferentialGnssObservation[] observations
