"""Pure-python reactive controller (no ROS imports -> unit-testable).

Right-hand wall following with obstacle avoidance. Used to drive the robot
autonomously while slam_toolbox builds the map (no teleoperation needed).
"""
import math
import numpy as np


class WallFollower:
    def __init__(self, v_max=0.20, wall_dist=0.55, front_stop=0.50, range_max=3.5, seed=7):
        self.v_max = v_max
        self.wall_dist = wall_dist
        self.front_stop = front_stop
        self.range_max = range_max
        self.turning = False
        self.lost_steps = 0      # consecutive scans without a wall on the right
        self.hist = []           # (t, x, y) for loop / trap detection
        self.escape_until = 0.0  # while t < escape_until: head for open space
        self.rng = np.random.default_rng(seed)
        self.mode_t0 = None      # start time of current mode
        self.mode = 'wall'       # 'wall' (follow walls) <-> 'bounce' (random coverage)
        self.wall_time, self.bounce_time = 60.0, 40.0
        self.turn_left_steps = 0
        self.turn_dir = 1.0

    @staticmethod
    def _sector(ang, r, lo_deg, hi_deg, default):
        lo, hi = math.radians(lo_deg), math.radians(hi_deg)
        v = r[(ang >= lo) & (ang <= hi)]
        return float(v.min()) if v.size else default

    def step(self, ranges, angle_min, angle_inc, t=None, xy=None):
        """Return (linear_x, angular_z) for one LaserScan.

        t  : current time [s]      (optional, enables trap escape)
        xy : (x, y) odom position  (optional, enables trap escape)
        """
        r = np.asarray(ranges, dtype=float)
        r = np.where(np.isneginf(r), 0.12, r)            # below min range -> very close
        r = np.where(np.isfinite(r), r, self.range_max)  # +inf / nan -> nothing seen
        r = np.clip(r, 0.0, self.range_max)
        ang = angle_min + angle_inc * np.arange(len(r))
        ang = (ang + math.pi) % (2 * math.pi) - math.pi  # wrap to [-pi, pi]

        d = self.range_max
        front = self._sector(ang, r, -25, 25, d)
        front_left = self._sector(ang, r, 25, 70, d)
        front_right = self._sector(ang, r, -70, -25, d)
        right = self._sector(ang, r, -110, -70, d)
        left = self._sector(ang, r, 70, 110, d)

        # mode scheduler: alternate wall following and random bouncing
        if t is not None:
            if self.mode_t0 is None:
                self.mode_t0 = t
            span = self.wall_time if self.mode == 'wall' else self.bounce_time
            if t - self.mode_t0 > span:
                self.mode = 'bounce' if self.mode == 'wall' else 'wall'
                self.mode_t0, self.turning, self.turn_left_steps = t, False, 0
        if self.mode == 'bounce':
            return self._bounce(front, front_left, front_right, right, left)

        # 0) trap / orbit detection: < 0.8 m net progress in 20 s -> head for open space
        if t is not None and xy is not None:
            self.hist.append((t, xy[0], xy[1]))
            self.hist = [h for h in self.hist if t - h[0] <= 20.0]
            if (t >= self.escape_until and self.hist[-1][0] - self.hist[0][0] > 19.0 and
                    math.hypot(xy[0] - self.hist[0][1], xy[1] - self.hist[0][2]) < 0.8):
                self.escape_until = t + 9.0
                self.hist = []
                self.turning = False
            if t < self.escape_until and front >= self.front_stop:
                k = int(np.argmax(np.convolve(r, np.ones(21) / 21, mode='same')))
                err = ang[k]           
                       # heading of the most open direction
                if abs(err) > math.radians(12):
                    return 0.0, float(np.clip(1.5 * err, -0.8, 0.8))
                return self.v_max, 0.0

        
        # 1) Blocked ahead -> turn towards the more open side
        if front < self.front_stop and not self.turning:
            self.turn_dir = 1.0 if front_left >= front_right else -1.0
            self.turning = True

        if self.turning:
            if front > self.front_stop + 0.25:
                self.turning = False
            else:
                return 0.0, 0.8 * self.turn_dir

        # 2) Nothing nearby -> drive straight to find a wall
        if min(front, front_left, front_right, right, left) > 1.3:
            return self.v_max, 0.0

        # 3) Wall lost on the right -> briefly curve right, then move straight
        if right > 1.0 and front_right > 1.0:
            self.lost_steps += 1
            if self.lost_steps < 12:
                return self.v_max * 0.7, -0.25
            return self.v_max, 0.0
        else:
            self.lost_steps = 0

        # 4) Follow the wall using proportional control
        err = right - self.wall_dist
        w = -1.4 * err

        if front_right < self.wall_dist * 0.9:
            w += 0.5

        if front_left < 0.35:
            w -= 0.3

        w = float(np.clip(w, -0.5, 0.8))
        v = max(0.12, self.v_max * (1.0 - 0.5 * min(1.0, abs(w) / 0.8)))
        return v, w

    def _bounce(self, front, fl, fr, right, left):
        """Random-walk coverage: go straight, on obstacle turn a random angle."""
        if self.turn_left_steps > 0:                       # executing a random turn
            self.turn_left_steps -= 1
            return 0.0, 0.8 * self.turn_dir
        if front < self.front_stop or min(fl, fr) < 0.35:
            self.turn_dir = 1.0 if (fl + left) > (fr + right) else -1.0   # toward the open side
            if self.rng.random() < 0.25:
                self.turn_dir = -self.turn_dir
            # 0.8 rad/s * 0.1 s/scan -> 0.08 rad per scan; pick 60..170 deg
            self.turn_left_steps = int(self.rng.uniform(60, 170) / 4.6)
            return 0.0, 0.8 * self.turn_dir
        w = 0.0
        if left < 0.4:
            w -= 0.4
        if right < 0.4:
            w += 0.4
        return self.v_max, w
