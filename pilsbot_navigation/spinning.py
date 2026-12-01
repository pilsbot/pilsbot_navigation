"""How the package's nodes spin until ros2 launch or Ctrl-C stops them."""

import rclpy
from rclpy.executors import ExternalShutdownException


def spin_until_shutdown(node):
    """
    Spin node until the shutdown, then destroy it and shut rclpy down.

    A stop (SIGINT, SIGTERM through ros2 launch) ends it quietly, so the
    process exits with 0. That includes a RuntimeError once the context is
    shut down: rclpy 3.3 (Humble) can fail in take_message while SIGINT
    shuts the context down ("Unable to convert call argument to Python
    object"; seen in rtabmap_map_offset and pilsbot_simulation's relay). A
    RuntimeError while the context is still up is a real failure and is
    raised.
    """
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if node.context.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown(context=node.context)
