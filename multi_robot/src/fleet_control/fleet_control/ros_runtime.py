"""Signals request a stop; ROS contexts close only after callbacks have drained."""
import signal
import weakref
import rclpy
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor, ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from tf2_ros import Buffer


class PeerTransformBuffer(Buffer):
    """Keep dynamic TF history within the current ROS clock epoch."""

    def __init__(self, clock):
        super().__init__()
        self._peer_clock = clock
        reference = weakref.ref(self)

        def reset(_jump):
            buffer = reference()
            if buffer is not None:
                # Humble's Python listener does not clear on a clock jump.
                # BufferCore preserves /tf_static. New dynamic samples are
                # required before the normal pose freshness checks can pass.
                buffer.clear()

        self._jump_handler = clock.create_jump_callback(
            JumpThreshold(min_forward=Duration(seconds=1), min_backward=Duration(seconds=-1),
                          on_clock_change=True), post_callback=reset)

    def set_transform(self, transform, authority):
        # A delayed /tf packet stamped before a rollback may arrive after
        # clear(). Do not let it push the whole dynamic cache into the future.
        stamp = transform.header.stamp
        if stamp.sec*1_000_000_000 + stamp.nanosec > self._peer_clock.now().nanoseconds + 500_000_000:
            return
        super().set_transform(transform, authority)


class RosRuntime:
    def __init__(self):
        self.stopping = False
        self.previous_handlers = {}

    def request_stop(self, signum, frame):
        # Raising KeyboardInterrupt in a TF/DDS Python binding can turn an
        # ordinary signal into SystemError. Never invalidate a live callback.
        self.stopping = True

    def __enter__(self):
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            self.previous_handlers[sig] = signal.signal(sig, self.request_stop)
        try:
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        except BaseException:
            self.restore_handlers()
            raise
        return self

    def ok(self):
        return not self.stopping and rclpy.ok()

    def spin(self, node, executor=None):
        node._fleet_stopping = lambda: self.stopping
        executor = executor or SingleThreadedExecutor()
        executor.add_node(node)
        try:
            while self.ok():
                executor.spin_once(timeout_sec=.1)
        except ExternalShutdownException:
            pass
        finally:
            executor.shutdown()

    def restore_handlers(self):
        for sig, handler in self.previous_handlers.items():
            signal.signal(sig, handler)

    def __exit__(self, exc_type, exc, traceback):
        try:
            rclpy.try_shutdown()
        finally:
            self.restore_handlers()
