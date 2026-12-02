#!/usr/bin/env python3
# Copyright 2026 Pilsbot
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Stand-in for robot_state_publisher that loses get_parameters answers.

It serves the robot_description parameter like robot_state_publisher, but
takes the first N get_parameters requests without ever answering them. On the
wire this looks like a response the middleware dropped, e.g. rmw_fastrtps'
"failed to send response ... (timeout)" when the client's response reader was
not matched yet.

Usage: robot_description_server.py <urdf file> <number of requests to drop>
"""

import sys

import rclpy
from rclpy.node import Node


def main():
    urdf_path, drop = sys.argv[1], int(sys.argv[2])
    with open(urdf_path) as f:
        urdf = f.read()

    rclpy.init()
    node = Node('robot_state_publisher')
    node.declare_parameter('robot_description', urdf)

    service = next(s for s in node.services if s.srv_name.endswith('/get_parameters'))
    send_response = service.send_response
    count = 0

    def lossy_send_response(response, header):
        nonlocal count
        count += 1
        if count <= drop:
            print(f'dropped get_parameters request {count} (no answer sent)', flush=True)
            return
        send_response(response, header)
        print(f'answered get_parameters request {count}', flush=True)

    service.send_response = lossy_send_response
    print(f'serving robot_description, dropping the first {drop} get_parameters request(s)',
          flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
