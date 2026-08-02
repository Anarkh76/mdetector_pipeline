#!/usr/bin/env python3
"""Build a persistent static voxel map from M-detector ``std_points``.

Phase-3 takeover implementation, 2026-08-02.

Important invariants:
* one voxel receives at most one observation per input message;
* observation counters saturate at ``min_static_observations``;
* confirmed voxels are tracked incrementally, so publishing never scans all
  unconfirmed voxels;
* PointCloud2 input and output conversion is vectorised;
* output uses the most recent input timestamp and a transient-local QoS.
"""

from __future__ import annotations

import resource
import time
from typing import Dict, Optional, Set

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_srvs.srv import Trigger


# Three signed 21-bit voxel indices are packed into one uint64/Python int.
# At voxel_size=0.15 m the supported coordinate range is about +/-157 km.
KEY_BITS = 21
KEY_MASK = (1 << KEY_BITS) - 1
KEY_BIAS = 1 << (KEY_BITS - 1)
Y_SHIFT = KEY_BITS
X_SHIFT = KEY_BITS * 2


class StaticMapAccumulator(Node):
    """Accumulate multi-frame-confirmed M-detector static voxels."""

    def __init__(self) -> None:
        super().__init__('static_map_accumulator')

        self.declare_parameter('input_static_topic', '/m_detector/std_points')
        self.declare_parameter('output_map_topic', '/m_detector/clean_static_map')
        self.declare_parameter('map_frame', 'camera_init')
        self.declare_parameter('voxel_size', 0.15)
        self.declare_parameter('min_static_observations', 3)
        self.declare_parameter('publish_rate', 1.0)
        self.declare_parameter('max_voxels', 3_000_000)
        self.declare_parameter('max_points', 3_000_000)
        self.declare_parameter('stats_period', 5.0)
        self.declare_parameter('enabled', True)

        self.input_topic = str(self.get_parameter('input_static_topic').value)
        self.output_topic = str(self.get_parameter('output_map_topic').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.voxel_size = float(self.get_parameter('voxel_size').value)
        self.min_obs = int(self.get_parameter('min_static_observations').value)
        self.publish_rate = float(self.get_parameter('publish_rate').value)
        self.max_voxels = int(self.get_parameter('max_voxels').value)
        self.max_points = int(self.get_parameter('max_points').value)
        self.stats_period = float(self.get_parameter('stats_period').value)
        self.enabled = bool(self.get_parameter('enabled').value)

        if self.voxel_size <= 0.0:
            raise ValueError('voxel_size must be > 0')
        if self.min_obs < 1:
            raise ValueError('min_static_observations must be >= 1')
        if self.publish_rate <= 0.0 or self.stats_period <= 0.0:
            raise ValueError('publish_rate and stats_period must be > 0')
        if self.max_voxels < 1 or self.max_points < 1:
            raise ValueError('max_voxels and max_points must be >= 1')

        # key -> observation count. Counts saturate at min_obs.
        self._observations: Dict[int, int] = {}
        self._confirmed: Set[int] = set()
        self._map_dirty = False
        self._last_stamp = None
        self._input_frame_seen: Optional[str] = None

        self.total_frames = 0
        self.total_points_received = 0
        self.total_unique_observations = 0
        self.total_publishes = 0
        self.total_read_errors = 0
        self.total_out_of_range = 0
        self.total_capacity_drops = 0
        self.total_confirmed_capacity_drops = 0
        self._callback_seconds = 0.0
        self._callback_max_seconds = 0.0
        self._publish_seconds = 0.0
        self._publish_max_seconds = 0.0
        self._last_stats_wall = time.monotonic()
        self._last_stats_frames = 0

        output_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._subscription = self.create_subscription(
            PointCloud2,
            self.input_topic,
            self._pointcloud_callback,
            qos_profile_sensor_data,
        )
        self._publisher = self.create_publisher(
            PointCloud2,
            self.output_topic,
            output_qos,
        )
        self._publish_timer = self.create_timer(
            1.0 / self.publish_rate,
            self._publish_map,
        )
        self._stats_timer = self.create_timer(
            self.stats_period,
            self._log_periodic_stats,
        )
        self._reset_service = self.create_service(
            Trigger,
            '~/reset',
            self._reset_callback,
        )
        self._stats_service = self.create_service(
            Trigger,
            '~/get_stats',
            self._get_stats_callback,
        )

        self._fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]

        self.get_logger().info(
            '[PARAM] '
            f'input={self.input_topic} output={self.output_topic} '
            f'frame={self.map_frame} voxel_size={self.voxel_size:.3f} '
            f'min_obs={self.min_obs} publish_rate={self.publish_rate:.3f} '
            f'max_voxels={self.max_voxels} max_points={self.max_points} '
            f'enabled={self.enabled} output_qos=reliable+transient_local'
        )

    def _extract_unique_keys(self, msg: PointCloud2) -> tuple[np.ndarray, int, int]:
        """Return unique packed voxel keys, raw point count and range drops."""
        # Do not request only x/y/z: Humble keeps point_step padding in the
        # structured dtype. Access named fields directly and then copy into a
        # compact float32 array.
        structured = point_cloud2.read_points(
            msg,
            field_names=None,
            skip_nans=False,
        )
        raw_count = int(structured.shape[0])
        if raw_count == 0:
            return np.empty(0, dtype=np.uint64), 0, 0

        names = structured.dtype.names or ()
        if not all(name in names for name in ('x', 'y', 'z')):
            raise ValueError(f'PointCloud2 lacks xyz fields; fields={names}')

        xyz = np.empty((raw_count, 3), dtype=np.float32)
        xyz[:, 0] = structured['x']
        xyz[:, 1] = structured['y']
        xyz[:, 2] = structured['z']
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        if xyz.size == 0:
            return np.empty(0, dtype=np.uint64), raw_count, 0

        indices = np.floor(xyz / np.float32(self.voxel_size)).astype(np.int64)
        in_range = np.logical_and(
            indices >= -KEY_BIAS,
            indices < KEY_BIAS,
        ).all(axis=1)
        out_of_range = int(indices.shape[0] - np.count_nonzero(in_range))
        indices = indices[in_range]
        if indices.size == 0:
            return np.empty(0, dtype=np.uint64), raw_count, out_of_range

        unsigned = (indices + KEY_BIAS).astype(np.uint64, copy=False)
        packed = (
            (unsigned[:, 0] << np.uint64(X_SHIFT))
            | (unsigned[:, 1] << np.uint64(Y_SHIFT))
            | unsigned[:, 2]
        )
        return np.unique(packed), raw_count, out_of_range

    def _pointcloud_callback(self, msg: PointCloud2) -> None:
        if not self.enabled:
            return

        started = time.perf_counter()
        self.total_frames += 1
        self._last_stamp = msg.header.stamp

        if self._input_frame_seen is None:
            self._input_frame_seen = msg.header.frame_id
            if self._input_frame_seen != self.map_frame:
                self.get_logger().warn(
                    f'Input frame is {self._input_frame_seen!r}, but map_frame is '
                    f'{self.map_frame!r}; points are not transformed by this node.'
                )

        try:
            unique_keys, raw_count, out_of_range = self._extract_unique_keys(msg)
        except Exception as exc:  # keep the pipeline alive and make failures countable
            self.total_read_errors += 1
            self.get_logger().error(
                f'[READ_ERROR #{self.total_read_errors}] {type(exc).__name__}: {exc}'
            )
            return

        self.total_points_received += raw_count
        self.total_out_of_range += out_of_range
        self.total_unique_observations += int(unique_keys.size)

        observations = self._observations
        confirmed = self._confirmed
        min_obs = self.min_obs
        capacity_left = self.max_voxels - len(observations)
        newly_confirmed = 0

        # Iteration is over unique voxels, not raw points. Python int keys keep
        # dictionary memory much lower than tuple + nested-dict records.
        for numpy_key in unique_keys:
            key = int(numpy_key)
            old_count = observations.get(key)
            if old_count is None:
                if capacity_left <= 0:
                    self.total_capacity_drops += 1
                    continue
                observations[key] = 1
                capacity_left -= 1
                if min_obs == 1:
                    if len(confirmed) < self.max_points:
                        confirmed.add(key)
                        newly_confirmed += 1
                    else:
                        self.total_confirmed_capacity_drops += 1
                continue

            if old_count >= min_obs:
                continue
            new_count = old_count + 1
            observations[key] = new_count
            if new_count == min_obs:
                if len(confirmed) < self.max_points:
                    confirmed.add(key)
                    newly_confirmed += 1
                else:
                    self.total_confirmed_capacity_drops += 1

        if newly_confirmed:
            self._map_dirty = True

        elapsed = time.perf_counter() - started
        self._callback_seconds += elapsed
        self._callback_max_seconds = max(self._callback_max_seconds, elapsed)

    def _confirmed_xyz(self) -> np.ndarray:
        """Convert confirmed packed keys to voxel-centre xyz coordinates."""
        count = len(self._confirmed)
        keys = np.fromiter(self._confirmed, dtype=np.uint64, count=count)
        x = ((keys >> np.uint64(X_SHIFT)) & np.uint64(KEY_MASK)).astype(np.int64)
        y = ((keys >> np.uint64(Y_SHIFT)) & np.uint64(KEY_MASK)).astype(np.int64)
        z = (keys & np.uint64(KEY_MASK)).astype(np.int64)
        indices = np.column_stack((x, y, z)) - KEY_BIAS
        return (
            (indices.astype(np.float32) + np.float32(0.5))
            * np.float32(self.voxel_size)
        )

    def _publish_map(self, force: bool = False) -> None:
        if not self.enabled or not self._confirmed:
            return
        if not force and not self._map_dirty:
            return

        started = time.perf_counter()
        xyz = self._confirmed_xyz()
        msg = PointCloud2()
        if self._last_stamp is not None:
            msg.header.stamp = self._last_stamp
        else:
            msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.height = 1
        msg.width = int(xyz.shape[0])
        msg.fields = self._fields
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = msg.point_step * msg.width
        msg.is_dense = True
        msg.data = xyz.astype('<f4', copy=False).tobytes(order='C')
        self._publisher.publish(msg)

        self.total_publishes += 1
        self._map_dirty = False
        elapsed = time.perf_counter() - started
        self._publish_seconds += elapsed
        self._publish_max_seconds = max(self._publish_max_seconds, elapsed)
        self.get_logger().info(
            f'[MAP] publish={self.total_publishes} points={msg.width} '
            f'voxels={len(self._observations)} frames={self.total_frames} '
            f'duration_ms={elapsed * 1000.0:.1f}'
        )

    def _log_periodic_stats(self) -> None:
        now = time.monotonic()
        wall_delta = max(now - self._last_stats_wall, 1e-6)
        frame_delta = self.total_frames - self._last_stats_frames
        frame_rate = frame_delta / wall_delta
        callback_avg_ms = (
            self._callback_seconds / self.total_frames * 1000.0
            if self.total_frames else 0.0
        )
        publish_avg_ms = (
            self._publish_seconds / self.total_publishes * 1000.0
            if self.total_publishes else 0.0
        )
        rss_mib = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0
        self.get_logger().info(
            '[STATS] '
            f'frames={self.total_frames} frame_rate_wall={frame_rate:.2f}Hz '
            f'input_points={self.total_points_received} '
            f'unique_observations={self.total_unique_observations} '
            f'voxels={len(self._observations)} confirmed={len(self._confirmed)} '
            f'publishes={self.total_publishes} read_errors={self.total_read_errors} '
            f'capacity_drops={self.total_capacity_drops} '
            f'callback_avg_ms={callback_avg_ms:.1f} '
            f'callback_max_ms={self._callback_max_seconds * 1000.0:.1f} '
            f'publish_avg_ms={publish_avg_ms:.1f} '
            f'publish_max_ms={self._publish_max_seconds * 1000.0:.1f} '
            f'max_rss_mib={rss_mib:.1f}'
        )
        self._last_stats_wall = now
        self._last_stats_frames = self.total_frames

    def _reset_callback(self, _request: Trigger.Request, response: Trigger.Response):
        old_voxels = len(self._observations)
        old_confirmed = len(self._confirmed)
        self._observations.clear()
        self._confirmed.clear()
        self._map_dirty = False
        self._last_stamp = None
        self._input_frame_seen = None
        self.total_frames = 0
        self.total_points_received = 0
        self.total_unique_observations = 0
        self.total_publishes = 0
        self.total_read_errors = 0
        self.total_out_of_range = 0
        self.total_capacity_drops = 0
        self.total_confirmed_capacity_drops = 0
        self._callback_seconds = 0.0
        self._callback_max_seconds = 0.0
        self._publish_seconds = 0.0
        self._publish_max_seconds = 0.0
        self._last_stats_wall = time.monotonic()
        self._last_stats_frames = 0
        response.success = True
        response.message = (
            f'cleared voxels={old_voxels}, confirmed={old_confirmed}'
        )
        self.get_logger().info(f'[RESET] {response.message}')
        return response

    def _get_stats_callback(
        self,
        _request: Trigger.Request,
        response: Trigger.Response,
    ):
        """Return synchronous counters even after rosbag /clock has stopped."""
        response.success = True
        response.message = (
            f'frames={self.total_frames} '
            f'points_received={self.total_points_received} '
            f'unique_observations={self.total_unique_observations} '
            f'voxels={len(self._observations)} '
            f'confirmed={len(self._confirmed)} '
            f'publishes={self.total_publishes} '
            f'read_errors={self.total_read_errors} '
            f'capacity_drops={self.total_capacity_drops}'
        )
        return response

    def destroy_node(self) -> None:
        # A final publish makes the log/map state deterministic when the bag
        # stops between timer ticks. It is safe if no subscriber is present.
        try:
            self._publish_map(force=True)
        except Exception as exc:
            self.get_logger().error(f'[FINAL_PUBLISH_ERROR] {exc}')
        rss_mib = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0
        self.get_logger().info(
            '[SHUTDOWN_STATS] '
            f'frames={self.total_frames} points_received={self.total_points_received} '
            f'unique_observations={self.total_unique_observations} '
            f'voxels={len(self._observations)} confirmed={len(self._confirmed)} '
            f'publishes={self.total_publishes} read_errors={self.total_read_errors} '
            f'out_of_range={self.total_out_of_range} '
            f'capacity_drops={self.total_capacity_drops} '
            f'confirmed_capacity_drops={self.total_confirmed_capacity_drops} '
            f'max_rss_mib={rss_mib:.1f}'
        )
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node: Optional[StaticMapAccumulator] = None
    try:
        node = StaticMapAccumulator()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
