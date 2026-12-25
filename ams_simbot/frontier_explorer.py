#!/usr/bin/env python3

import math
import heapq
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from tf2_ros import Buffer, TransformListener
from rclpy.duration import Duration
from rclpy.time import Time


class FrontierExplorer(Node):

    def __init__(self):
        super().__init__('frontier_explorer')

        self.declare_parameter('min_frontier_size', 2)
        self.declare_parameter('map_topic', '/map')

        self.min_frontier_size = self.get_parameter(
            'min_frontier_size').value

        self.map_sub = self.create_subscription(
            OccupancyGrid,
            self.get_parameter('map_topic').value,
            self.map_callback,
            10
        )

        self.last_map = None
        self.latest_scan = None
        self.latest_odom = None
        self.current_path = []
        self.current_target = None
        self.last_plan_time = 0.0
        self.visited_frontiers = []
        self.frontier_reached_radius = 0.20

        self.max_linear_speed = 0.12
        self.max_angular_speed = 0.45
        self.obstacle_stop_distance = 0.40
        self.goal_tolerance = 0.20
        self.lookahead_distance = 0.35

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)

        self.control_timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info('Frontier explorer initialized')

    def map_callback(self, msg):
        self.last_map = msg

    def scan_callback(self, msg):
        self.latest_scan = msg

    def odom_callback(self, msg):
        self.latest_odom = msg

    def publish_stop(self):
        self.cmd_pub.publish(Twist())

    def angle_distance(self, a, b):
        return math.atan2(math.sin(a - b), math.cos(a - b))

    def get_scan_distance(self, scan, angle, width=0.20):
        if scan is None or not scan.ranges:
            return float('inf')

        values = []

        for i, distance in enumerate(scan.ranges):
            ray_angle = scan.angle_min + i * scan.angle_increment
            difference = self.angle_distance(ray_angle, angle)

            if abs(difference) <= width / 2.0:
                if math.isfinite(distance) and distance >= scan.range_min:
                    values.append(distance)

        return min(values) if values else float('inf')

    def grid_to_world(self, gx, gy):
        info = self.last_map.info
        origin = info.origin

        q = origin.orientation
        origin_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        local_x = (gx + 0.5) * info.resolution
        local_y = (gy + 0.5) * info.resolution

        wx = origin.position.x + (
            math.cos(origin_yaw) * local_x -
            math.sin(origin_yaw) * local_y
        )
        wy = origin.position.y + (
            math.sin(origin_yaw) * local_x +
            math.cos(origin_yaw) * local_y
        )

        return wx, wy

    def follow_path(self, pose):
        if not self.current_path or self.last_map is None:
            self.publish_stop()
            return

        rx, ry, yaw = pose

        world_path = [
            self.grid_to_world(x, y)
            for x, y in self.current_path
        ]

        nearest_index = min(
            range(len(world_path)),
            key=lambda i: math.hypot(
                world_path[i][0] - rx,
                world_path[i][1] - ry
            )
        )

        final_point = world_path[-1]
        final_distance = math.hypot(
            final_point[0] - rx,
            final_point[1] - ry
        )

        if final_distance <= self.goal_tolerance:
            self.publish_stop()

            if self.current_target is not None:
                self.visited_frontiers.append(self.current_target)

            self.current_path = []
            self.current_target = None
            self.last_plan_time = 0.0
            self.get_logger().info('Frontier reached and marked as visited.')
            return

        target_index = nearest_index

        while target_index < len(world_path) - 1:
            point = world_path[target_index]
            distance = math.hypot(point[0] - rx, point[1] - ry)

            if distance >= self.lookahead_distance:
                break

            target_index += 1

        target = world_path[target_index]

        target_yaw = math.atan2(target[1] - ry, target[0] - rx)
        heading_error = self.angle_distance(target_yaw, yaw)

        # Check obstacles in the direction of the planned path.
        front = self.get_scan_distance(
            self.latest_scan, heading_error, 0.5
        )

        if front < self.obstacle_stop_distance:
            self.publish_stop()

            # Avoid immediately selecting the same blocked frontier.
            blocked_target = self.current_target
            if blocked_target is not None:
                self.visited_frontiers.append(blocked_target)

            self.current_path = []
            self.current_target = None
            self.last_plan_time = 0.0

            self.get_logger().warning(
                f'Obstacle detected at {front:.2f} m. '
                f'Discarding blocked path to {blocked_target}; replanning.'
            )
            return

        cmd = Twist()

        if abs(heading_error) > math.radians(30):
            cmd.angular.z = max(
                -self.max_angular_speed,
                min(self.max_angular_speed, 1.2 * heading_error)
            )
        else:
            speed_factor = max(
                0.35,
                1.0 - abs(heading_error) / math.radians(90)
            )

            cmd.linear.x = self.max_linear_speed * speed_factor
            cmd.angular.z = max(
                -self.max_angular_speed,
                min(self.max_angular_speed, heading_error)
            )

        self.cmd_pub.publish(cmd)

    def get_robot_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                'map',
                'base_footprint',
                Time(),
                timeout=Duration(seconds=0.2)
            )

            translation = transform.transform.translation
            rotation = transform.transform.rotation

            yaw = math.atan2(
                2.0 * (rotation.w * rotation.z +
                       rotation.x * rotation.y),
                1.0 - 2.0 * (rotation.y ** 2 + rotation.z ** 2)
            )

            return translation.x, translation.y, yaw

        except Exception:
            return None

    def world_to_grid(self, x, y):
        if self.last_map is None:
            return None

        info = self.last_map.info
        origin = info.origin

        ox = origin.position.x
        oy = origin.position.y
        q = origin.orientation

        origin_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        dx = x - ox
        dy = y - oy

        local_x = math.cos(origin_yaw) * dx + math.sin(origin_yaw) * dy
        local_y = -math.sin(origin_yaw) * dx + math.cos(origin_yaw) * dy

        gx = int(math.floor(local_x / info.resolution))
        gy = int(math.floor(local_y / info.resolution))

        if 0 <= gx < info.width and 0 <= gy < info.height:
            return gx, gy

        return None

    def make_traversible_grid(self):
        if self.last_map is None:
            return None

        info = self.last_map.info
        grid = np.asarray(
            self.last_map.data, dtype=np.int16
        ).reshape((info.height, info.width))

        free = (grid >= 0) & (grid < 50)
        occupied = grid >= 50

        # Inflate occupied cells to provide robot clearance.
        radius = max(1, int(math.ceil(0.25 / info.resolution)))
        height, width = grid.shape
        inflated = np.zeros_like(occupied)

        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                if dx * dx + dy * dy > radius * radius:
                    continue

                src_y0 = max(0, -dy)
                src_y1 = min(height, height - dy)
                src_x0 = max(0, -dx)
                src_x1 = min(width, width - dx)

                dst_y0 = max(0, dy)
                dst_y1 = min(height, height + dy)
                dst_x0 = max(0, dx)
                dst_x1 = min(width, width + dx)

                inflated[dst_y0:dst_y1, dst_x0:dst_x1] |= (
                    occupied[src_y0:src_y1, src_x0:src_x1]
                )

        # Unknown cells remain blocked; only known free cells are traversable.
        return free & ~inflated

    def find_path(self, start, goal, traversible):
        height, width = traversible.shape
        sx, sy = start
        gx, gy = goal

        if not (0 <= sx < width and 0 <= sy < height):
            return None

        if not (0 <= gx < width and 0 <= gy < height):
            return None

        if not traversible[sy, sx] or not traversible[gy, gx]:
            return None

        frontier = [(0.0, (sx, sy))]
        came_from = {}
        cost_so_far = {(sx, sy): 0.0}

        moves = [
            (1, 0, 1.0), (-1, 0, 1.0),
            (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)),
            (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2))
        ]

        while frontier:
            _, current = heapq.heappop(frontier)

            if current == (gx, gy):
                path = [current]
                while current in came_from:
                    current = came_from[current]
                    path.append(current)
                path.reverse()
                return path

            cx, cy = current

            for dx, dy, step_cost in moves:
                nx, ny = cx + dx, cy + dy

                if not (0 <= nx < width and 0 <= ny < height):
                    continue

                if not traversible[ny, nx]:
                    continue

                # Prevent diagonal movement through obstacle corners.
                if dx != 0 and dy != 0:
                    if (not traversible[cy, nx] or
                            not traversible[ny, cx]):
                        continue

                neighbor = (nx, ny)
                new_cost = cost_so_far[current] + step_cost

                if new_cost >= cost_so_far.get(neighbor, float('inf')):
                    continue

                cost_so_far[neighbor] = new_cost
                came_from[neighbor] = current

                heuristic = math.hypot(gx - nx, gy - ny)
                heapq.heappush(
                    frontier,
                    (new_cost + heuristic, neighbor)
                )

        return None

    def select_frontier(self, robot_cell, traversible):
        clusters = self.find_frontiers(traversible)
        candidates = []
        resolution = self.last_map.info.resolution

        rx, ry = robot_cell

        path_failures = 0
        short_paths = 0
        visited_cells = 0

        for cluster in clusters:
            # Try the frontier cell farthest from the robot.
            ordered_cells = sorted(
                cluster,
                key=lambda cell: math.hypot(
                    cell[1] - rx, cell[0] - ry
                ),
                reverse=True
            )

            for target in ordered_cells:
                already_visited = any(
                    math.hypot(
                        target[0] - visited[0],
                        target[1] - visited[1]
                    ) * resolution < self.frontier_reached_radius
                    for visited in self.visited_frontiers
                )

                if already_visited:
                    visited_cells += 1
                    continue

                ty, tx = target
                path = self.find_path(
                    robot_cell, (tx, ty), traversible
                )

                if path is None:
                    path_failures += 1
                    if path_failures == 1:
                        sx, sy = robot_cell
                        self.get_logger().warning(
                            f"A* first failure: start={(sx, sy)}, "
                            f"goal={(tx, ty)}, "
                            f"start_safe={traversible[sy, sx]}, "
                            f"goal_safe={traversible[ty, tx]}, "
                            f"free_cells={int(np.count_nonzero(traversible))}"
                        )
                    continue

                if len(path) < 6:
                    short_paths += 1
                    continue

                score = len(path) / math.sqrt(len(cluster))
                candidates.append(
                    (score, target, path, len(cluster))
                )
                break

        if not candidates:
            self.get_logger().warning(
                f"Frontier diagnostic: clusters={len(clusters)}, "
                f"path_failures={path_failures}, "
                f"short_paths={short_paths}, "
                f"visited_cells={visited_cells}"
            )
            return None

        candidates.sort(key=lambda item: item[0])
        return candidates[0][1:]

    def nearest_free_cell(self, robot_cell, traversible, max_radius=10):
        gx, gy = robot_cell
        height, width = traversible.shape

        if 0 <= gx < width and 0 <= gy < height:
            if traversible[gy, gx]:
                return robot_cell

        for radius in range(1, max_radius + 1):
            candidates = []

            for dy in range(-radius, radius + 1):
                for dx in range(-radius, radius + 1):
                    if max(abs(dx), abs(dy)) != radius:
                        continue

                    nx, ny = gx + dx, gy + dy

                    if (0 <= nx < width and 0 <= ny < height
                            and traversible[ny, nx]):
                        candidates.append((dx * dx + dy * dy, nx, ny))

            if candidates:
                _, nx, ny = min(candidates)
                return nx, ny

        return None

    def control_loop(self):
        if (self.last_map is None or
                self.latest_scan is None or
                self.latest_odom is None):
            self.publish_stop()
            return

        pose = self.get_robot_pose()
        if pose is None:
            return

        now = self.get_clock().now().nanoseconds * 1e-9

        # Keep following the current route until it is reached.
        if not self.current_path:
            robot_cell = self.world_to_grid(pose[0], pose[1])
            if robot_cell is None:
                self.publish_stop()
                return

            traversible = self.make_traversible_grid()
            if traversible is None:
                self.publish_stop()
                return

            planning_cell = self.nearest_free_cell(
                robot_cell, traversible
            )

            if planning_cell is None:
                self.publish_stop()
                self.get_logger().warning(
                    'No safe free cell found near the robot.'
                )
                return

            result = self.select_frontier(planning_cell, traversible)

            if result is None:
                self.publish_stop()
                self.current_path = []
                self.current_target = None
                self.get_logger().info(
                    'No reachable frontiers found; waiting for map updates.'
                )
                self.last_plan_time = now
                return

            target, path, cluster_size = result
            self.current_target = target
            self.current_path = path
            self.last_plan_time = now

            self.get_logger().info(
                f'New frontier: {target}, path cells: {len(path)}, '
                f'cluster size: {cluster_size}'
            )

        self.follow_path(pose)

    def find_frontiers(self, traversible):
        if self.last_map is None:
            return []

        msg = self.last_map
        width = msg.info.width
        height = msg.info.height

        grid = np.asarray(msg.data, dtype=np.int16).reshape(
            (height, width))

        free = (grid >= 0) & (grid < 50)
        unknown = (grid == -1)

        adjacent_unknown = np.zeros_like(unknown, dtype=bool)

        adjacent_unknown[1:, :] |= unknown[:-1, :]
        adjacent_unknown[:-1, :] |= unknown[1:, :]
        adjacent_unknown[:, 1:] |= unknown[:, :-1]
        adjacent_unknown[:, :-1] |= unknown[:, 1:]

        # Only consider frontier cells that have safe robot clearance.
        frontier_mask = free & adjacent_unknown & traversible

        return self.cluster_frontiers(frontier_mask)

    def cluster_frontiers(self, mask):
        height, width = mask.shape
        visited = np.zeros_like(mask, dtype=bool)
        clusters = []

        for y in range(height):
            for x in range(width):
                if not mask[y, x] or visited[y, x]:
                    continue

                queue = deque([(y, x)])
                visited[y, x] = True
                cluster = []

                while queue:
                    cy, cx = queue.popleft()
                    cluster.append((cy, cx))

                    for dy in (-1, 0, 1):
                        for dx in (-1, 0, 1):
                            if dy == 0 and dx == 0:
                                continue

                            ny, nx = cy + dy, cx + dx

                            if (0 <= ny < height and
                                    0 <= nx < width and
                                    mask[ny, nx] and
                                    not visited[ny, nx]):

                                visited[ny, nx] = True
                                queue.append((ny, nx))

                if len(cluster) >= self.min_frontier_size:
                    clusters.append(cluster)

        return clusters


def main():
    rclpy.init()
    node = FrontierExplorer()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.publish_stop()
        except Exception:
            pass

        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
