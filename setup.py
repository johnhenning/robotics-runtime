from pybind11.setup_helpers import Pybind11Extension
from setuptools import setup

setup(
    ext_modules=[
        Pybind11Extension(
            "robotics_runtime._native", ["src/bindings.cpp"], include_dirs=["include"], cxx_std=20
        )
    ]
)
