"""Compatibility fixes for DroneKit, applied before it is first imported.

DroneKit 2.9.2 still reads ``collections.MutableMapping``, which Python 3.10
removed. Restoring the alias here means nobody has to edit site-packages.
"""

import collections
import collections.abc


def apply() -> None:
    if not hasattr(collections, "MutableMapping"):
        collections.MutableMapping = collections.abc.MutableMapping  # type: ignore[attr-defined]
