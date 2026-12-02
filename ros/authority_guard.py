"""Standalone bench tools that send motion themselves (pick_place_sim.py demo, teach_keyboard.py, sync_eval.py,
check_real_arm.py --fix) must never run beside the twin: the twin's motion authority (etee_hold.py) would no longer be
the only node commanding the arm. They call refuse_if_twin_authority() first."""
import sys
import time


def twin_authority_present(node, wait_s: float = 1.5) -> bool:
    import rclpy
    t_end = time.monotonic() + wait_s
    while time.monotonic() < t_end:
        if node.count_publishers('/twin/motion_authority') > 0:
            return True
        rclpy.spin_once(node, timeout_sec=0.1)
    return node.count_publishers('/twin/motion_authority') > 0


def refuse_if_twin_authority(node, tool: str) -> None:
    if twin_authority_present(node):
        print(f'REFUSED: {tool} sends its own arm/controller commands, but the twin motion authority (etee_hold.py) '
              f'is running on this ROS domain. Stop the twin (bash twin.sh --cleanup) or use the twin GUI/gate.')
        node.destroy_node()
        import rclpy
        if rclpy.ok():
            rclpy.shutdown()
        sys.exit(3)
