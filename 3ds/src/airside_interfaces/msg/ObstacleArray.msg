# Every obstacle at one point in time
# Mirrors gnc obstacle_avoidance ObstacleSnapshot

std_msgs/Header header  # Stamp is when the obstacles were sampled
bool healthy  # False if the obstacles cannot be trusted
Obstacle[] obstacles
