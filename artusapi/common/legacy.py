"""
Sarcomere Dynamics Software License Notice
------------------------------------------
This software is developed by Sarcomere Dynamics Inc. for use with the ARTUS family of robotic products,
including ARTUS Lite, ARTUS+, ARTUS Dex, and Hyperion.

Copyright (c) 2023–2026, Sarcomere Dynamics Inc. All rights reserved.

Licensed under the Sarcomere Dynamics Software License.
See the LICENSE file in the repository for full details.
"""

"""Old public names kept working after a rename.

A renamed attribute or method stays reachable under its old name with one
line in the class body:

    class Joint:
        max_force = LegacyName("max_effort")

Reading ``joint.max_force`` then reads ``joint.max_effort``, and writing it
writes ``max_effort``, so the two can never disagree. Methods are aliased the
same way and warn the caller toward the new name:

    helper_decode_fault_record = LegacyName(
        "_helper_decode_fault_record", warn=True
    )
"""

import warnings


class LegacyName:
    """Descriptor that forwards an old name to the attribute that replaced it.

    Args:
        new_name: Name of the attribute or method that replaced this one.
        warn: Emit a DeprecationWarning on every read. Use it for methods,
            whose calls are few; leave it off for attributes, which a
            control loop may read every cycle.
    """

    def __init__(self, new_name: str, warn: bool = False):
        self.new_name = new_name
        self.warn = warn
        self.old_name = None  # set by __set_name__

    def __set_name__(self, owner, name: str) -> None:
        self.old_name = name

    def __get__(self, instance, owner=None):
        if self.warn:
            # A private replacement is not offered to callers: no "use ...".
            replacement = (
                "" if self.new_name.startswith("_") else f"; use {self.new_name}"
            )
            warnings.warn(
                f"{self.old_name} is legacy{replacement}",
                DeprecationWarning,
                stacklevel=2,
            )
        if instance is None:
            # Class access: the replacement if the class has it (a method),
            # otherwise this descriptor (an attribute set per instance).
            return getattr(owner, self.new_name, self)
        return getattr(instance, self.new_name)

    def __set__(self, instance, value) -> None:
        setattr(instance, self.new_name, value)
