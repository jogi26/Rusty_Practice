# One instruction for the arm. Sent on /arm/command.
string action     # "move", "stop" or "centre"
string joint      # for "move": "base", "shoulder", "elbow" or "gripper"
float32 degrees   # for "move": where to go, in degrees from the joint's middle
