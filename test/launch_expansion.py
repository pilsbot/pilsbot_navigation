# Expands a launch file's description without starting anything, for the
# fast launch file tests (test_*_launch.py).
import contextlib
import importlib.util
import logging

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
import launch.logging
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.utilities import evaluate_parameters


def expand(launch_file, **arguments):
    """
    Declare the arguments and run the OpaqueFunctions, like `ros2 launch` does.

    Actions whose condition is false are left out; an included launch file
    is expanded in place, after its launch arguments are set (Humble's
    IncludeLaunchDescription does not scope them). Returns the context and
    the remaining actions (the nodes, typically) in order.
    """
    context, actions, _ = expand_with_includes(launch_file, **arguments)
    return context, actions


def expand_with_includes(launch_file, **arguments):
    """As expand, and also return the IncludeLaunchDescriptions it expanded, in order."""
    spec = importlib.util.spec_from_file_location(launch_file.stem.replace('.', '_'),
                                                  launch_file)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    context = LaunchContext()
    context.launch_configurations.update(arguments)
    pending = list(module.generate_launch_description().entities)
    actions = []
    includes = []
    while pending:
        entity = pending.pop(0)
        condition = getattr(entity, 'condition', None)
        if condition is not None and not condition.evaluate(context):
            continue
        if isinstance(entity, DeclareLaunchArgument):
            entity.visit(context)  # applies the default and checks the choices
        elif isinstance(entity, OpaqueFunction):
            pending[:0] = entity.visit(context) or []
        elif isinstance(entity, IncludeLaunchDescription):
            includes.append(entity)
            for name, value in entity.launch_arguments:
                context.launch_configurations[evaluate(context, name)] = \
                    evaluate(context, value)
            source = entity.launch_description_source
            pending[:0] = source.get_launch_description(context).entities
        else:
            actions.append(entity)
    return context, actions, includes


def evaluate(context, substitutions):
    return perform_substitutions(context, normalize_to_list_of_substitutions(substitutions))


def merged_parameters(context, parameters):
    """One dict of a node's parameters, later entries winning, as the node sees them."""
    merged = {}
    for entry in evaluate_parameters(context, parameters or []):
        merged.update(entry)
    # launch_ros makes lists tuples; the YAML they come from has lists.
    return {name: list(value) if isinstance(value, tuple) else value
            for name, value in merged.items()}


@contextlib.contextmanager
def launch_log(log_dir):
    """
    Collect what launch files log through launch.logging during an expansion.

    Yields the list of logging records, which `ros2 launch` would print on
    the screen. launch.logging's log file goes to log_dir (an existing
    directory), not ~/.ros/log. launch.logging is reset before and after.
    """
    records = []

    class Collect(logging.Handler):
        def emit(self, record):
            records.append(record)

    launch.logging.reset()
    launch.logging.launch_config.log_dir = str(log_dir)
    launch.logging.launch_config.screen_handler = Collect()
    try:
        yield records
    finally:
        launch.logging.reset()


def warnings_in(records):
    """Return the messages of the records at warning level or above."""
    return [record.getMessage() for record in records if record.levelno >= logging.WARNING]
