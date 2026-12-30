"""Modules that extend Basilisk; each is imported by its own name, as ``bsk_modules.lidar``."""

import sys

from ._bsk_compatibility import check_basilisk_compatibility as _check_basilisk

_check_basilisk()
del _check_basilisk

from Basilisk.architecture import cSysModel as _cSysModel  # noqa: E402

sys.modules.setdefault("cSysModel", _cSysModel)

# Before any module: it registers the message classes their ports use.
from . import messaging  # noqa: E402

__all__ = ["messaging"]
