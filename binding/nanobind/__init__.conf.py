# ruff: noqa: F403, RUF100

import os
import sys

if hasattr(os, "add_dll_directory"):
    os.add_dll_directory("@CMAKE_INSTALL_PREFIX@/bin")

from . import _rbdyn
from ._rbdyn import *

parsers = _rbdyn.parsers
sys.modules[__name__ + ".parsers"] = parsers
