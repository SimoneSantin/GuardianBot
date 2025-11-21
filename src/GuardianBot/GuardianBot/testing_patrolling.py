# --- replace sound_cb and lidar_cb in your class with this improved version ---

def __init__(self):
    ...
    # smoothing
    self.sound_angle_ema = None
    self.ema_alpha = 0.25  # smoothing factor, tune 0..1 (higher = less smoothing)
    # logging throttle
    self._last_log_time = 0.0
    ...

def sound_cb(self, msg: Float32):
    # Record arrival time with ROS clock (Float32 has no header)
    now = self.get_clock().now().to_sec()
    self.last_sound_time = now

    # Expect degrees. If mic uses radians change accordingly.
    raw_angle = float(msg.data)

    # initialize EMA
    if self.sound_angle_ema is None:
        self.sound_angle_ema = raw_angle
    else:
        self.sound_angle_ema = (self.ema_alpha * raw_angle +
                                (1.0 - self.ema_alpha) * self.sound_angle_ema)

    self.sound_angle = float(self.sound_angle_ema)  # use smoothed angle
    # reduce log spam
    if now - self._last_log_time > 0.5:
        self.get_logger().info(f"[SOUND] raw={raw_angle:.1f}° smoothed={self.sound_angle:.1f}°")
        self._last_log_time = now

def _angle_to_index(self, scan: LaserScan, angle_deg: float):
    """Convert angle in degrees (robot frame, 0 = forward, positive left) to scan index.
       Returns clamped int index."""
    # Convert deg->rad and adjust with sign convention if needed
    angle_rad = np.deg2rad(angle_deg) * self.angle_sign

    # LaserScan angle_min .. angle_max correspond to indices 0..N-1
    # Ensure angle is within [angle_min, angle_max]
    a_min = scan.angle_min
    a_max = scan.angle_max
    # wrap angle into [-pi, pi] then clamp
    # if scan covers full 360°, wrapping may be needed
    # but simplest: clamp into [a_min, a_max]
    if angle_rad < a_min:
        angle_rad = a_min
    if angle_rad > a_max:
        angle_rad = a_max

    idx = int(round((angle_rad - a_min) / scan.angle_increment))
    idx = max(0, min(len(scan.ranges) - 1, idx))
    return idx

def lidar_cb(self, msg: LaserScan):
    ranges = np.array(msg.ranges, dtype=float)
    n = ranges.size
    if n == 0:
        return

    # Clean invalids
    invalid = (~np.isfinite(ranges)) | (ranges <= 0.0)
    if np.any(invalid):
        ranges[invalid] = self.far_range

    # quick helpers
    window = max(1, int(self.scan_window_fraction * n))

    def sector_median_idx(center_idx):
        start = max(0, center_idx - window)
        end = min(n, center_idx + window + 1)
        return float(np.median(ranges[start:end]))

    # compute conventional front/left/right only for diagnostics:
    mid_idx = n // 2
    left_idx = n // 4
    right_idx = n - n // 4  # positive index toward end
    front = sector_median_idx(mid_idx)
    left = sector_median_idx(left_idx)
    right = sector_median_idx(right_idx)

    # Determine obstacle distance in the *sound direction* if sound is fresh
    sound_dist = self.far_range
    time_since_sound = self.get_clock().now().to_sec() - self.last_sound_time
    if time_since_sound < self.sound_timeout:
        sound_idx = self._angle_to_index(msg, self.sound_angle)
        sound_dist = sector_median_idx(sound_idx)

    # Throttled debug log
    now = self.get_clock().now().to_sec()
    if now - self._last_log_time > 1.0:
        self.get_logger().debug(f"[LIDAR] front={front:.2f} left={left:.2f} right={right:.2f} sound_dist={sound_dist:.2f}")
        self._last_log_time = now

    twist = Twist()

    # FRONT avoidance (hysteresis) using front sector (existing behaviour)
    if not self.in_front_avoid and front < self.avoid_front_threshold_enter:
        self.in_front_avoid = True
        self.get_logger().warn("[AVOID] ENTER front avoidance: backing + turning")

    if self.in_front_avoid:
        if front > self.avoid_front_threshold_exit:
            self.in_front_avoid = False
            self.get_logger().info("[AVOID] EXIT front avoidance: clear")
        else:
            twist.linear.x = self.avoid_backup_speed
            if left < right:
                twist.angular.z = -abs(self.avoid_turn_speed)
            else:
                twist.angular.z = abs(self.avoid_turn_speed)
            self.cmd_pub.publish(twist)
            return

    # Side avoidance unchanged
    if left < self.safe_distance or right < self.safe_distance:
        if left < right:
            twist.linear.x = 0.0
            twist.angular.z = -abs(self.avoid_turn_speed)
            self.get_logger().warn("[AVOID] LEFT obstacle → turning RIGHT")
        else:
            twist.linear.x = 0.0
            twist.angular.z = abs(self.avoid_turn_speed)
            self.get_logger().warn("[AVOID] RIGHT obstacle → turning LEFT")
        self.cmd_pub.publish(twist)
        return

    # FOLLOW sound if fresh, but check obstacle in that direction first
    if time_since_sound < self.sound_timeout:
        angle_rad = np.deg2rad(self.sound_angle) * self.angle_sign
        ang_cmd = angle_rad * self.turn_k
        ang_cmd = max(-self.max_angular, min(self.max_angular, ang_cmd))

        # If obstacle in the sound direction is close, do not drive forward
        if sound_dist < self.safe_distance + 0.05:
            # rotate in place toward the sound but don't move forward
            twist.linear.x = 0.0
            twist.angular.z = ang_cmd if abs(ang_cmd) > 0.01 else 0.2 * np.sign(ang_cmd or 1.0)
            self.get_logger().info(f"[FOLLOW] sound blocked at {sound_dist:.2f} m → rotate only")
        else:
            # reduce forward speed when turning sharply
            turn_sharpness = min(1.0, abs(ang_cmd) / (0.6))  # 0.6 rad is "sharp" threshold
            v = self.forward_speed * (1.0 - 0.75 * turn_sharpness)  # slow down up to 75%
            twist.linear.x = max(0.0, v)
            twist.angular.z = ang_cmd
            self.get_logger().info(f"[FOLLOW] sound={self.sound_angle:.1f}° cmd_ang={ang_cmd:.3f} v={twist.linear.x:.2f}")

    else:
        # SEARCH mode
        twist.linear.x = 0.0
        twist.angular.z = 0.30
        self.get_logger().info("[SEARCH] No recent sound → rotating slowly")

    self.cmd_pub.publish(twist)
