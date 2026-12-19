# What the drive node is telling the motors. Published on /drive/status.
# These are commanded speeds, not measured ones: the motors have no encoders yet.
float32 left_speed     # m/s, forward is positive
float32 right_speed    # m/s, forward is positive
bool is_moving
bool command_stale     # true when no recent /cmd_vel has arrived, so the rover is stopped
