#!/usr/bin/env python3
"""Ask the twin's motion authority (etee_hold.py) to bring the arm to the real 'home' pose.

  python3 go_home.py                 asks YES, then sends a gated go_home request and waits for the result
  python3 go_home.py --launcher-sim  used by twin.sh in SIMULATION only (the gate refuses launcher homing on --real)

v6: this script no longer plans or executes anything itself. etee_hold.py must be running; it plans the joint move,
checks every waypoint against the table/fence limits, times it at the twin's speed cap, and supervises it with the
same watchdog, 100 ms joint-state stall stop and operator override as jogging. The all-zero SRDF 'zero' pose is
never a target: HOME_Q below is the measured home.
"""
import argparse
import sys

import build_scene as bs

# The real arm's home pose, read from /xarm/joint_states (radians). NOT the all-zeros SRDF 'zero'.
HOME_Q = list(bs.HOME_Q)
HOME = {f'joint{i}': q for i, q in enumerate(HOME_Q, start=1)}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--launcher-sim', action='store_true', help='source=launcher (simulation start-up only)')
    ap.add_argument('--timeout', type=float, default=120.0)
    args = ap.parse_args()
    if bs.is_dangerous_all_zero_pose(HOME_Q):
        print('REFUSED: HOME_Q is all-zero (below table)!')
        return 2
    srdf_ok, srdf_msg = bs.check_custom_home_srdf()
    if not srdf_ok:
        print(f'WARNING: {srdf_msg}')

    import rclpy
    from rclpy.node import Node
    from gate_client import GateClient

    if args.launcher_sim:
        approval, source = 'YES', 'launcher'
    else:
        print('Moving to the real home pose through the twin motion authority (etee_hold.py).')
        print('Real arm: supervisor present, E-stop in reach, area clear.')
        approval, source = input('Type YES to continue: ').strip(), 'operator_cli'
        if approval != 'YES':
            return 1
    rclpy.init()
    node = Node('go_home_client')
    gc = GateClient(node)
    res = gc.request('go_home', source, approval=approval, timeout_s=args.timeout,
                     spin=lambda t: rclpy.spin_once(node, timeout_sec=t))
    print(f'go_home: {res.get("status")} {res.get("reason", "")}')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if res.get('status') in ('completed', 'succeeded') else 1


if __name__ == '__main__':
    sys.exit(main())
