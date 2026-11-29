# A circular obstacle to avoid, e.g. AEAC traffic
# Mirrors gnc obstacle_avoidance CircleObstacle, in latitude/longitude

float64 lat
float64 lon
float64 radius_m  # Keep-away radius in meters
float64 east_mps 0.0  # East velocity in m/s, 0 if static
float64 north_mps 0.0  # North velocity in m/s, 0 if static
