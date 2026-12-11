#!/usr/bin/env python3
"""Compare header stamps on the VIS and NIR raw HSI streams."""

from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Float32


def _stamp_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class CameraSyncMonitor(Node):
    """Publish VIS-minus-NIR header-stamp skew for the nearest frames."""

    def __init__(self) -> None:
        super().__init__('camera_sync_monitor')

        self.declare_parameter('vis_topic', '/hsi/vis/raw')
        self.declare_parameter('nir_topic', '/hsi/nir/raw')
        self.declare_parameter('skew_topic', '/debug/hsi_sync/vis_minus_nir_sec')
        self.declare_parameter('print_period_sec', 1.0)
        self.declare_parameter('history_length', 30)
        self.declare_parameter('start_delay_ms', 2500.0)

        vis_topic = str(self.get_parameter('vis_topic').value)
        nir_topic = str(self.get_parameter('nir_topic').value)
        skew_topic = str(self.get_parameter('skew_topic').value)
        self._print_period = float(self.get_parameter('print_period_sec').value)
        self._start_delay_sec = float(self.get_parameter('start_delay_ms').value) / 1000.0
        if self._start_delay_sec < 0.0:
            self._start_delay_sec = 0.0
        history_length = int(self.get_parameter('history_length').value)
        if history_length < 1:
            history_length = 1

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._vis_stamps: deque[float] = deque(maxlen=history_length)
        self._nir_stamps: deque[float] = deque(maxlen=history_length)
        self._periods = {'vis': float('nan'), 'nir': float('nan')}
        self._first_stamp = {'vis': None, 'nir': None}
        self._measure_after = None
        self._warned_zero = False
        self._last_print = self.get_clock().now()
        self._reset_window()

        self.create_subscription(Image, vis_topic, self._on_vis, qos)
        self.create_subscription(Image, nir_topic, self._on_nir, qos)
        self._skew_pub = self.create_publisher(Float32, skew_topic, 10)

        self.get_logger().info(
            f'Comparing header stamps on {vis_topic} and {nir_topic}. '
            f'Publishing vis-nir seconds on {skew_topic} '
            '(positive means the VIS stamp is later). '
            f'Ignoring the first {self._start_delay_sec:.3f} s after the earlier camera starts.'
        )

    def _on_vis(self, msg: Image) -> None:
        self._on_frame('vis', msg)

    def _on_nir(self, msg: Image) -> None:
        self._on_frame('nir', msg)

    def _on_frame(self, which: str, msg: Image) -> None:
        stamp = msg.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            if not self._warned_zero:
                self.get_logger().warn(f'Ignoring zero header stamp on {which}')
                self._warned_zero = True
            return

        t = _stamp_sec(stamp)
        if not self._startup_complete(which, t):
            return
        own = self._vis_stamps if which == 'vis' else self._nir_stamps
        other = self._nir_stamps if which == 'vis' else self._vis_stamps
        if own:
            self._periods[which] = t - own[-1]
        own.append(t)
        if not other:
            return

        nearest = min(other, key=lambda sample: abs(sample - t))
        skew = (t - nearest) if which == 'vis' else (nearest - t)

        out = Float32()
        out.data = float(skew)
        self._skew_pub.publish(out)

        self._n += 1
        self._sum += skew
        abs_skew = abs(skew)
        if abs_skew < self._min_abs:
            self._min_abs = abs_skew
        if abs_skew > self._max_abs:
            self._max_abs = abs_skew
        self._last_skew = skew
        self._maybe_print()

    def _startup_complete(self, which: str, t: float) -> bool:
        """True once both cameras are up and the start stagger has elapsed."""
        if self._first_stamp[which] is None:
            self._first_stamp[which] = t

        if self._measure_after is None:
            if self._first_stamp['vis'] is None or self._first_stamp['nir'] is None:
                return False
            earlier = min(self._first_stamp['vis'], self._first_stamp['nir'])
            later = max(self._first_stamp['vis'], self._first_stamp['nir'])
            gap = later - earlier
            self._measure_after = max(later, earlier + self._start_delay_sec)
            self._vis_stamps.clear()
            self._nir_stamps.clear()
            self.get_logger().info(
                f'First-frame gap is {gap:.3f} s. '
                f'Skew stats start once both cameras are up and '
                f'{self._start_delay_sec:.3f} s have passed since the earlier camera. '
                'That start delay is not subtracted from later stamps.'
            )

        return t >= self._measure_after

    def _maybe_print(self) -> None:
        if self._n == 0:
            return
        now = self.get_clock().now()
        elapsed = (now - self._last_print).nanoseconds * 1e-9
        if self._print_period > 0.0 and elapsed < self._print_period:
            return
        mean = self._sum / self._n
        self.get_logger().info(
            f'n={self._n} vis-nir last={self._last_skew:+.4f} s '
            f'mean={mean:+.4f} s |dt| min={self._min_abs:.4f} max={self._max_abs:.4f} s '
            f'| vis_period={self._periods["vis"]:.4f} s '
            f'nir_period={self._periods["nir"]:.4f} s'
        )
        self._last_print = now
        self._reset_window()

    def _reset_window(self) -> None:
        self._n = 0
        self._sum = 0.0
        self._min_abs = float('inf')
        self._max_abs = 0.0
        self._last_skew = 0.0


def main(args=None) -> None:
    """Run the camera sync monitor until interrupted."""
    rclpy.init(args=args)
    node = CameraSyncMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
