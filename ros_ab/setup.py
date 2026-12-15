#!/usr/bin/env python3
from setuptools import setup
from catkin_pkg.python_setup import generate_distutils_setup

setup(**generate_distutils_setup(
    packages=["blf_three_layer_1027"],
    package_dir={"": "src"},
    package_data={"blf_three_layer_1027": ["*.py"]},
))
