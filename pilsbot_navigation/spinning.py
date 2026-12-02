"""How the package's nodes spin until ros2 launch or Ctrl-C stops them."""

import time

import rclpy
from rclpy.executors import ExternalShutdownException

# s: how long a RuntimeError from spinning waits for the shutdown that may
# have caused it.
SHUTDOWN_GRACE = 2.0


def shutting_down(context, grace):
    """Return whether the context is shut down within grace seconds."""
    deadline = time.monotonic() + grace
    while context.ok():
        if time.monotonic() >= deadline:
            return False
        time.sleep(0.01)
    return True


def spin_until_shutdown(node):
    """
    Spin node until the shutdown, then destroy it and shut rclpy down.

    A stop (SIGINT, SIGTERM through ros2 launch) ends it quietly, so the
    process exits with 0. That includes a RuntimeError caused by the
    shutdown: rclpy 3.3 (Humble) shuts the contexts down from its signal
    handler's thread, and take_message can fail meanwhile ("Unable to
    convert call argument to Python object"; seen in rtabmap_map_offset,
    heading_initialiser and pilsbot_simulation's relay), also before the
    context reports the shutdown. A RuntimeError not followed by the
    shutdown within SHUTDOWN_GRACE seconds is a real failure and is raised.
    """
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if not shutting_down(node.context, SHUTDOWN_GRACE):
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown(context=node.context)
