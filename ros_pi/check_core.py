"""Run the ROS package tests against the adjacent controller, never the installed one."""
import sys
import types
import unittest
from pathlib import Path
import control_app

if __name__ == '__main__':
    package = types.ModuleType('blf_three_layer_1027')
    package.control_app = control_app
    sys.modules[package.__name__] = package
    sys.modules[package.__name__ + '.control_app'] = control_app
    tests = unittest.defaultTestLoader.discover(str(Path(__file__).parent / 'tests'))
    sys.exit(not unittest.TextTestRunner().run(tests).wasSuccessful())
