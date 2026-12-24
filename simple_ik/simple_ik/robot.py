"""Settings. Order: right leg, then left (hip roll, hip pitch, knee, ankle pitch, ankle roll)."""
import os
import numpy as np
from ament_index_python.packages import get_package_share_directory
from simple_ik.kinematics import Leg

URDF = os.path.join(get_package_share_directory('simple_ik'), 'humanoid_kinematics.urdf')
LEGS = [
    Leg(URDF, ['hip_R_joint', 'hip_knee_R_joint', 'knee_R_joint',
               'ankle1_R_joint', 'ankle2_R_joint']),
    Leg(URDF, ['hip_L_joint', 'hip_knee_L_joint', 'knee_L_joint',
               'ankel1_L_joint', 'ankel2_L_joint']),
]
# joint limits (degrees)
LOWER = np.radians([[-45, -90, -130, -90, -45], [-45, -90, 0, -90, -45]])
UPPER = np.radians([[45, 90, 0, 90, 45], [45, 90, 130, 90, 45]])
# starting guess (bent knee)
SEED = np.radians([[0, 25, -50, 25, 0], [0, 25, 50, -25, 0]])
# servo = OFFSET + DIRECTION * joint_angle
OFFSET = np.full((2, 5), 90.0)
DIRECTION = np.ones((2, 5))
