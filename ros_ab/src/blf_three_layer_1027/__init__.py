"""Independent STM32 telemetry, three-stage controller, and ROS panel."""

"""Allow catkin's generated cfg subpackage and source files to coexist."""

from pkgutil import extend_path

# Catkin creates `blf_three_layer_1027.cfg` in the devel space. Extending the
# package path keeps it visible when tests also add this source directory.
__path__ = extend_path(__path__, __name__)
