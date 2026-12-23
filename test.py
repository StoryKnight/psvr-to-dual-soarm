import time
import openvr

vr = openvr.init(openvr.VRApplication_Background)
poses = []

try:
    while True:
        poses = vr.getDeviceToAbsoluteTrackingPose(
            openvr.TrackingUniverseStanding, 0, openvr.k_unMaxTrackedDeviceCount
        )
        for i in range(openvr.k_unMaxTrackedDeviceCount):
            if vr.getTrackedDeviceClass(i) == openvr.TrackedDeviceClass_Controller:
                role = vr.getControllerRoleForTrackedDeviceIndex(i)
                if poses[i].bPoseIsValid:
                    m = poses[i].mDeviceToAbsoluteTracking
                    # Translation vector (X, Y, Z in meters)
                    pos = (m[0][3], m[1][3], m[2][3])
                    _, state = vr.getControllerState(i)
                    trigger = state.rAxis[1].x  # Analog trigger 0.0 -> 1.0
                    print(f"Role {role} | Pos: {pos} | Trigger: {trigger:.2f}")
        time.sleep(1 / 60)
finally:
    openvr.shutdown()