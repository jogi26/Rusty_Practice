# What the arm node is telling the servos. Published on /arm/status.
# Angles are commanded, not measured: hobby servos cannot report where they are.
bool position_known   # false after power-on, until "centre" has been sent
bool moving
float32 base          # degrees from the joint's middle
float32 shoulder
float32 elbow
float32 gripper
string note           # why the last instruction was refused; empty if it was accepted
