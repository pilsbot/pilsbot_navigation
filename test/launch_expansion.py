# Expands a launch file's description without starting anything, for the
# fast launch file tests (test_*_launch.py).
import importlib.util

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.utilities import evaluate_parameters


def expand(launch_file, **arguments):
    """Declare the arguments and run the OpaqueFunctions, like `ros2 launch` does."""
    spec = importlib.util.spec_from_file_location(launch_file.stem.replace('.', '_'),
                                                  launch_file)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    context = LaunchContext()
    context.launch_configurations.update(arguments)
    pending = list(module.generate_launch_description().entities)
    actions = []
    while pending:
        entity = pending.pop(0)
        if isinstance(entity, DeclareLaunchArgument):
            entity.visit(context)  # applies the default and checks the choices
        elif isinstance(entity, OpaqueFunction):
            pending[:0] = entity.visit(context) or []
        else:
            actions.append(entity)
    return context, actions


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
