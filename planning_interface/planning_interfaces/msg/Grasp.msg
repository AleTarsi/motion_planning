# One grasp of one object, as returned by the grasp planner.
geometry_msgs/TransformStamped  w_h_ee      # end-effector pose, in the frame of the object pose it was computed from
GraspInfo                       info        # object label, grasp_id (index in the object's QD archive), object_id (index in the request)
float32                         score       # ranking score, higher is better
sensor_msgs/JointState          q_fingers   # finger joint positions at the grasp
sensor_msgs/JointState          q_fingers_pregrasp  # finger joint positions at the pre-grasp (open hand)
int32                           grasp_mode  # grasp mode from the QD archive
