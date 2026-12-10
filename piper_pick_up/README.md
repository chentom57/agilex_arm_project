# Piper H AnyGrasp pickup

See [Traditional Chinese instructions](README.zh-TW.md). This port defaults to execution after GUI confirmation and has not been validated for real robot grasping.

## Hand handover status

The hand landmarker runs separately in `~/venvs/hand_landmarker` using `~/agx_arm_ws/hand_landmarker/hand_landmarker_node.py`. After pick and return, the GUI counts down five seconds before capturing a fresh palm point. The current handover goal is 10 cm above the captured palm, using the current TCP orientation. A failed plan triggers another capture; a successful plan is automatically executed only after the pre-execution freshness and displacement checks. Gripper release requires GUI confirmation.

Handover planning has repeatedly failed and physical handover is not validated. The hand and person are not collision objects, hand motion is not monitored during execution, and TCP distance excludes the gripper and carried object. Test with a stationary substitute and no person in the workspace.
