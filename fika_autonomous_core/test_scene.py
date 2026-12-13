"""Test script to verify UnifiedPlanningScene across all 25 recorded waypoints."""
import json
from fika_autonomous_core.scene import UnifiedPlanningScene

def main():
    scene = UnifiedPlanningScene(gui=False)
    free, dist, report = scene.check_collision(clearance_margin=0.015)
    print(f"Home Pose -> Free: {free}, Min Dist: {dist*1000:.1f}mm, Report: {report}")

    with open("/home/mullai/fika/fika_recorded_waypoints.json") as f:
        waypoints = json.load(f)

    print(f"\nChecking all {len(waypoints)} recorded waypoints:")
    for i, wp in enumerate(waypoints):
        ur10_q = wp["ur10"]["joints_rad"]
        ur10e_q = wp["ur10e"]["joints_rad"]
        scene.set_both_robot_joints(ur10_q, ur10e_q)
        wname = wp.get("name", "")

        # Check attached states according to waypoint sequence
        if i in [3, 4, 5, 6, 13, 19, 20]:
            if "kettle" not in scene.attached_objects:
                scene.attach_object("ur10e", "kettle")
        elif i >= 21:
            if "kettle" in scene.attached_objects:
                scene.detach_object("kettle")
                
        if i in [9, 10, 11, 12, 13, 14, 15]:
            if "cup_1" not in scene.attached_objects:
                scene.attach_object("ur10", "cup_1")
        elif i >= 16:
            if "cup_1" in scene.attached_objects:
                scene.detach_object("cup_1")

        free, dist, report = scene.check_collision(clearance_margin=0.005)
        status = "OK" if free else "COLLISION/PROXIMITY"
        rep_str = report if report else ""
        print(f"[{i:2d}] {wname:24s} -> {status:10s} (min_dist={dist*1000:5.1f}mm) | {rep_str}")

    scene.close()

if __name__ == "__main__":
    main()
