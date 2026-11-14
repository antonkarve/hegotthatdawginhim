"""
Typed parameter declaration for the mission_nav nodes.

Parameters are declared with a type and no default, so every value must come
from the package's config/ YAML (or the launch file).
"""

from typing import Any, Dict

from rclpy.node import Node
from rclpy.parameter import Parameter

STRING = Parameter.Type.STRING
DOUBLE = Parameter.Type.DOUBLE
INTEGER = Parameter.Type.INTEGER
BOOL = Parameter.Type.BOOL
DOUBLE_ARRAY = Parameter.Type.DOUBLE_ARRAY
INTEGER_ARRAY = Parameter.Type.INTEGER_ARRAY
STRING_ARRAY = Parameter.Type.STRING_ARRAY


def declare_typed(node: Node,
                  specs: Dict[str, Parameter.Type]) -> Dict[str, Any]:
    """
    Declare typed parameters and return their values by name.

    Raises ParameterUninitializedException if a value is missing from config.
    """
    for name, ptype in specs.items():
        node.declare_parameter(name, ptype)
    return {name: node.get_parameter(name).value for name in specs}
