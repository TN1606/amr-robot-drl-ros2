import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
import tf2_ros
import serial
import math
import time


class BaseControllerNode(Node):
    """
    Cau noi ROS 2 <-> ESP32-S3.

    Giao thuc that cua firmware (firmware/src/main.cpp):
      SET,<L|R>,<rpm>,<kp>,<ki>,<kd>,<cpr>   dat toc do + PID, reset bo dieu khien
      RUN,L | RUN,R | RUN,B                 bat dong co (B = ca hai banh)
      STOP,L | STOP,R | STOP,B              tat dong co
      PWM,<L|R|B>,<val>                     chay vong ho (khong dung trong node nay)
      PING -> PONG                          giu lien lac (firmware tu STOP sau 1500 ms)
      GET  -> CFG,...                       doc cau hinh PID hien tai
      TEL,L,<tgt>,<act>,<pwm>,<err>,<count>,R,...    telemetry 5 Hz
    """

    def __init__(self):
        super().__init__('base_controller_node')

        self.declare_parameter('wheel_radius', 0.0325)
        self.declare_parameter('wheel_separation', 0.180)
        self.declare_parameter('cpr', 1967.10)
        self.declare_parameter('serial_port', '/dev/ttyACM0')
        self.declare_parameter('baud_rate', 115200)

        # PID gains sent with every SET command. Defaults match the firmware
        # struct WheelController so behaviour does not change after reflash.
        self.declare_parameter('kp', 1.8)
        self.declare_parameter('ki', 3.0)
        self.declare_parameter('kd', 0.02)

        # Safety / timing
        self.declare_parameter('cmd_timeout', 0.8)        # s, no /cmd_vel -> stop
        self.declare_parameter('keepalive_period', 0.4)   # s, must be < 1.5 s
        self.declare_parameter('set_period', 0.45)         # s, SET resets the PID
        self.declare_parameter('rpm_change_threshold', 8.0)

        # Encoder polarity. Measured on the real robot: with both wheels
        # commanded +50 rpm the robot drives straight forward, the left
        # counter rises (+1296 counts / 13.5 cm) and the right counter falls
        # (-1262 counts / 13.1 cm). The right wheel is therefore mounted
        # mirrored, so its delta is negated before it reaches the odometry
        # math. If forward/backward odometry comes out inverted, flip BOTH
        # signs; if the robot appears to spin, flip one.
        self.declare_parameter('left_encoder_sign', 1.0)
        self.declare_parameter('right_encoder_sign', -1.0)

        self.left_sign = self.get_parameter('left_encoder_sign').value
        self.right_sign = self.get_parameter('right_encoder_sign').value

        self.r = self.get_parameter('wheel_radius').value
        self.L = self.get_parameter('wheel_separation').value
        self.cpr = self.get_parameter('cpr').value
        self.kp = self.get_parameter('kp').value
        self.ki = self.get_parameter('ki').value
        self.kd = self.get_parameter('kd').value
        self.cmd_timeout = self.get_parameter('cmd_timeout').value
        self.keepalive_period = self.get_parameter('keepalive_period').value
        self.set_period = self.get_parameter('set_period').value
        self.rpm_change_threshold = self.get_parameter('rpm_change_threshold').value

        port = self.get_parameter('serial_port').value
        baud = self.get_parameter('baud_rate').value

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.prev_left_count = None
        self.prev_right_count = None
        self.prev_time = self.get_clock().now()

        self.target_l_rpm = 0.0
        self.target_r_rpm = 0.0
        self.last_sent_l_rpm = 0.0
        self.last_sent_r_rpm = 0.0
        self.is_running = False
        self.last_cmd_time = time.time()
        self.last_tx_time = 0.0
        self.last_set_time = 0.0
        self.rx_buffer = b''

        # Connect to ESP32 Serial
        try:
            self.ser = serial.Serial(port, baud, timeout=0.02)
            self.ser.reset_input_buffer()
            self.get_logger().info(f"Connected to ESP32 on {port} @ {baud}")
            # Ask the firmware for its current PID configuration (logged once).
            self.ser.write(b"GET\n")
        except Exception as e:
            self.get_logger().error(f"Failed to open serial port {port}: {e}")
            self.ser = None

        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # 20 Hz loop for Serial I/O and Odometry
        self.timer = self.create_timer(0.05, self.update_loop)

    def cmd_vel_callback(self, msg: Twist):
        self.last_cmd_time = time.time()
        v = msg.linear.x
        w = msg.angular.z

        # Differential Drive Kinematics
        v_l = v - (w * self.L / 2.0)
        v_r = v + (w * self.L / 2.0)

        self.target_l_rpm = (v_l / (2.0 * math.pi * self.r)) * 60.0
        self.target_r_rpm = (v_r / (2.0 * math.pi * self.r)) * 60.0

    def update_loop(self):
        if self.ser is None or not self.ser.is_open:
            return

        now = time.time()
        # Watchdog: if no command received for > cmd_timeout, stop
        if now - self.last_cmd_time > self.cmd_timeout:
            self.target_l_rpm = 0.0
            self.target_r_rpm = 0.0

        self._send_motion(now)
        self._read_serial()

    # ------------------------------------------------------------------ TX

    def _write(self, line):
        try:
            self.ser.write((line + '\n').encode('ascii'))
            self.last_tx_time = time.time()
            return True
        except (serial.SerialException, OSError) as exc:
            self.get_logger().error(f"Serial write failed: {exc}")
            self.is_running = False
            try:
                self.ser.close()
            except Exception:
                pass
            return False

    def _send_set(self, l_rpm, r_rpm):
        self._write(
            f"SET,L,{l_rpm:.1f},{self.kp:.3f},{self.ki:.3f},{self.kd:.3f},{self.cpr:.2f}"
        )
        self._write(
            f"SET,R,{r_rpm:.1f},{self.kp:.3f},{self.ki:.3f},{self.kd:.3f},{self.cpr:.2f}"
        )

    def _send_motion(self, now):
        stopped = abs(self.target_l_rpm) < 1.0 and abs(self.target_r_rpm) < 1.0

        if stopped:
            if self.is_running:
                self._write("STOP,B")
                self.is_running = False
                self.last_sent_l_rpm = 0.0
                self.last_sent_r_rpm = 0.0
            return

        changed = (
            abs(self.target_l_rpm - self.last_sent_l_rpm) > self.rpm_change_threshold
            or abs(self.target_r_rpm - self.last_sent_r_rpm) > self.rpm_change_threshold
        )
        dir_changed = (
            (self.target_l_rpm * self.last_sent_l_rpm < 0.0)
            or (self.target_r_rpm * self.last_sent_r_rpm < 0.0)
        )

        if not self.is_running:
            # SET first (defines target + PID), then RUN,B to enable both motors.
            self._send_set(self.target_l_rpm, self.target_r_rpm)
            self._write("RUN,B")
            self.is_running = True
            self.last_set_time = now
            self.last_sent_l_rpm = self.target_l_rpm
            self.last_sent_r_rpm = self.target_r_rpm
            return

        # SET resets the controller (integral/PWM), so rate-limit it: one target
        # update every set_period instead of on every 20 Hz loop.
        if dir_changed or (changed and (now - self.last_set_time) >= self.set_period):
            self._send_set(self.target_l_rpm, self.target_r_rpm)
            self.last_set_time = now
            self.last_sent_l_rpm = self.target_l_rpm
            self.last_sent_r_rpm = self.target_r_rpm
        elif (now - self.last_tx_time) >= self.keepalive_period:
            # Firmware issues SAFE_STOP after 1500 ms without any command.
            self._write("PING")

    # ------------------------------------------------------------------ RX

    def _read_serial(self):
        try:
            waiting = self.ser.in_waiting
            if waiting:
                self.rx_buffer += self.ser.read(waiting)
        except (serial.SerialException, OSError) as exc:
            self.get_logger().error(f"Serial read failed: {exc}")
            self.is_running = False
            try:
                self.ser.close()
            except Exception:
                pass
            return

        # Guard against a missing newline flooding the buffer.
        if len(self.rx_buffer) > 4096:
            self.rx_buffer = self.rx_buffer[-1024:]

        while b'\n' in self.rx_buffer:
            raw, self.rx_buffer = self.rx_buffer.split(b'\n', 1)
            line = raw.decode('utf-8', errors='ignore').strip()
            if not line:
                continue

            if line.startswith("TEL,"):
                self._handle_telemetry(line)
            elif line == "PONG":
                pass
            elif line.startswith("CFG,"):
                self.get_logger().info(f"Firmware config: {line}")
            elif line.startswith("SAFE_STOP"):
                self.get_logger().warn(f"Firmware safety stop: {line}")
                self.is_running = False
                self.last_sent_l_rpm = 0.0
                self.last_sent_r_rpm = 0.0
            elif line.startswith("ERR,"):
                self.get_logger().warn(f"Firmware error: {line}")
            else:
                self.get_logger().debug(f"ESP32: {line}")

    def _handle_telemetry(self, line):
        # TEL,L,tgt,act,pwm,err,count,R,tgt,act,pwm,err,count
        parts = line.split(',')
        if len(parts) < 13 or parts[1] != 'L' or parts[7] != 'R':
            return
        try:
            l_count = int(float(parts[6]))
            r_count = int(float(parts[12]))
        except ValueError:
            return

        # Record actual encoder/PWM feedback beside the two wheel targets for
        # supervised diagnostics. Do not log idle frames or affect motor control.
        try:
            l_target, l_actual, l_pwm = map(float, parts[2:5])
            r_target, r_actual, r_pwm = map(float, parts[8:11])
            if any(abs(x) > 1.0 for x in (l_target, l_actual, l_pwm,
                                          r_target, r_actual, r_pwm)):
                self.get_logger().info(
                    f'WHEEL tgt=({l_target:.1f},{r_target:.1f})rpm '
                    f'act=({l_actual:.1f},{r_actual:.1f})rpm '
                    f'pwm=({l_pwm:.0f},{r_pwm:.0f}) count=({l_count},{r_count})')
        except ValueError:
            pass

        self.process_odometry(l_count, r_count)

    # ------------------------------------------------------------------ Odometry

    def process_odometry(self, l_count, r_count):
        current_time = self.get_clock().now()

        if self.prev_left_count is None:
            self.prev_left_count = l_count
            self.prev_right_count = r_count
            self.prev_time = current_time
            return

        delta_l = (l_count - self.prev_left_count) * self.left_sign
        delta_r = (r_count - self.prev_right_count) * self.right_sign

        # The ESP32 keeps leftTotalCount/rightTotalCount monotonic (SET/RUN do
        # not clear them), but a firmware reboot or a ZERO command restarts them
        # at 0. More than 10 wheel revolutions within one 200 ms telemetry frame
        # (~3000 RPM) is impossible, so treat it as a counter reset.
        max_reasonable = int(self.cpr * 10)
        if abs(delta_l) > max_reasonable or abs(delta_r) > max_reasonable:
            self.get_logger().warn(
                f"Encoder counter reset detected (dL={delta_l}, dR={delta_r}); "
                f"re-baselining odometry"
            )
            self.prev_left_count = l_count
            self.prev_right_count = r_count
            self.prev_time = current_time
            return

        self.prev_left_count = l_count
        self.prev_right_count = r_count

        dt = (current_time - self.prev_time).nanoseconds / 1e9
        self.prev_time = current_time

        if dt <= 0:
            return

        # Distance moved by each wheel
        dist_l = (delta_l / self.cpr) * (2.0 * math.pi * self.r)
        dist_r = (delta_r / self.cpr) * (2.0 * math.pi * self.r)

        d_dist = (dist_r + dist_l) / 2.0
        d_theta = (dist_r - dist_l) / self.L

        # Update pose
        self.x += d_dist * math.cos(self.theta + (d_theta / 2.0))
        self.y += d_dist * math.sin(self.theta + (d_theta / 2.0))
        self.theta += d_theta

        # Normalize theta [-pi, pi]
        self.theta = (self.theta + math.pi) % (2.0 * math.pi) - math.pi

        # Broadcast TF: odom -> base_link
        t = TransformStamped()
        t.header.stamp = current_time.to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0

        qz = math.sin(self.theta / 2.0)
        qw = math.cos(self.theta / 2.0)
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw

        self.tf_broadcaster.sendTransform(t)

        # Publish /odom
        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.twist.twist.linear.x = d_dist / dt if dt > 0 else 0.0
        odom.twist.twist.angular.z = d_theta / dt if dt > 0 else 0.0

        self.odom_pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = BaseControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.ser and node.ser.is_open:
            try:
                node.ser.write(b"STOP,B\n")
            except Exception:
                pass
            node.ser.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
