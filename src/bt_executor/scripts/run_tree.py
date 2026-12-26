#!/usr/bin/env python3
"""Validate or run a tree file.  run_tree.py TREE.xml [--validate] [--context '{"max_looks": 4}']"""
import argparse
import json
import os
import sys

import rclpy
from rclpy.action import ActionClient
from ament_index_python.packages import get_package_share_directory

from agentic_bt_interfaces.action import ExecuteTree
from agentic_bt_interfaces.srv import ValidateTree


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('tree', help='file, or the name of a shipped tree such as clear_table')
    ap.add_argument('--context', default='')
    ap.add_argument('--validate', action='store_true', help='only validate')
    ap.add_argument('--events', help='write events_json to this file')
    a = ap.parse_args()
    path = a.tree if os.path.exists(a.tree) else os.path.join(
        get_package_share_directory('bt_executor'), 'trees', a.tree + '.xml')
    with open(path) as f:
        xml = f.read()
    rclpy.init()
    node = rclpy.create_node('run_tree')

    if a.validate:
        cli = node.create_client(ValidateTree, '/bt/validate')
        if not cli.wait_for_service(5.0):
            sys.exit('bt_executor is not running')
        fut = cli.call_async(ValidateTree.Request(tree_xml=xml))
        rclpy.spin_until_future_complete(node, fut)
        print('valid' if fut.result().valid else '\n'.join(fut.result().errors))
        sys.exit(not fut.result().valid)

    cli = ActionClient(node, ExecuteTree, '/bt/execute')
    if not cli.wait_for_server(5.0):
        sys.exit('bt_executor is not running')
    fut = cli.send_goal_async(
        ExecuteTree.Goal(tree_xml=xml, context_json=a.context),
        feedback_callback=lambda m: print(f'{m.feedback.status:8} {m.feedback.node}'))
    rclpy.spin_until_future_complete(node, fut)
    handle = fut.result()
    if not handle.accepted:
        sys.exit('rejected: another tree is running')
    result = handle.get_result_async()
    try:
        rclpy.spin_until_future_complete(node, result)
    except KeyboardInterrupt:
        sys.exit('interrupted; the tree keeps running')
    r = result.result().result
    if a.events:
        with open(a.events, 'w') as f:
            f.write(r.events_json)
    print(json.dumps(json.loads(r.events_json)[-1], indent=1))
    sys.exit(not r.success)


if __name__ == '__main__':
    main()
