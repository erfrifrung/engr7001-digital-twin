"""Install permissive stand-ins for ROS 2 Python packages so ROS-free maths can be imported off-robot.

Only for offline audits / CI without ROS 2 Jazzy. Every attribute of a stubbed module is a MagicMock, so code that
merely *imports* rclpy, message types or tf2 at module level loads; anything that actually talks to ROS will not
work (and must not be exercised by tests using these stubs).

    import redteam.ros_stubs  # noqa: F401   (before importing build_scene, motion_gate, ...)
"""
from __future__ import annotations

import importlib.abc
import importlib.machinery
import importlib.util
import sys
import types
from unittest import mock

ROS_ROOTS = (
    'rclpy', 'std_msgs', 'geometry_msgs', 'sensor_msgs', 'moveit_msgs', 'shape_msgs', 'trajectory_msgs',
    'control_msgs', 'builtin_interfaces', 'tf2_ros', 'tf2_msgs', 'visualization_msgs', 'cv_bridge',
    'action_msgs', 'rosgraph_msgs', 'ament_index_python', 'launch', 'launch_ros', 'rcl_interfaces', 'lifecycle_msgs', 'xarm_msgs', 'message_filters', 'rclpy_message_converter',
)


class _StubModule(types.ModuleType):
    def __getattr__(self, name):           # any symbol: a MagicMock (classes, functions, constants)
        if name.startswith('__') and name.endswith('__'):
            raise AttributeError(name)
        val = mock.MagicMock(name=f'{self.__name__}.{name}')
        setattr(self, name, val)
        return val


class _Finder(importlib.abc.MetaPathFinder, importlib.abc.Loader):
    def find_spec(self, fullname, path, target=None):
        if fullname.split('.')[0] in ROS_ROOTS:
            return importlib.machinery.ModuleSpec(fullname, self, is_package=True)
        return None

    def create_module(self, spec):
        m = _StubModule(spec.name)
        m.__path__ = []
        m.__ros_stub__ = True
        return m

    def exec_module(self, module):
        return None


def install() -> bool:
    """Install the stubs unless real ROS 2 is importable. Returns True when stubs are active."""
    if importlib.util.find_spec('rclpy') is not None and not getattr(sys.modules.get('rclpy'), '__ros_stub__', False):
        return False
    if not any(isinstance(f, _Finder) for f in sys.meta_path):
        sys.meta_path.insert(0, _Finder())
    return True


ACTIVE = install()
