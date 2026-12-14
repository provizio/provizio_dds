#!/usr/bin/env python3
# Copyright 2026 Provizio Ltd.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Tests of QosDefaults' guidance on the attributes the history-depth split removed, and of its
per-type lookup.

keep_last_history_depth[_per_type] were split into datareader_ and datawriter_ variants. Code
still reading one is told what to read instead, on the class and on an instance, and code still
assigning one is refused, since the old attribute would be created and silently ignored. Names
that never existed get Python's usual message. Import-only -- no DDS participants involved."""

import sys
import traceback
from typing import Callable, List

import provizio_dds

QosDefaults = provizio_dds.QosDefaults

_failures: List[str] = []


def expect(condition: bool, description: str) -> bool:
    """Records a failure unless the condition holds, and returns the condition."""
    if not condition:
        print(f"FAIL: {description}")
        _failures.append(description)
    return condition


def _attribute_error(action: Callable[[], object]) -> str:
    """Runs the action and returns the message of the AttributeError it raises, or '' if none."""
    try:
        action()
    except AttributeError as error:
        return str(error)
    return ""


def test_removed_attributes_on_the_class() -> None:
    """Reading or assigning a removed class attribute is refused with its replacements named."""
    for name in ("keep_last_history_depth_per_type", "keep_last_history_depth"):
        for label, action in (
            ("reading", lambda: getattr(QosDefaults, name)),
            ("assigning", lambda: setattr(QosDefaults, name, {None: 4})),
        ):
            message = _attribute_error(action)
            expect("datareader_keep_last_history_depth" in message
                   and "datawriter_keep_last_history_depth" in message,
                   f"{label} QosDefaults.{name}: no migration guidance in {message!r}")
        expect(name not in vars(QosDefaults), f"assigning QosDefaults.{name} created it")


def test_removed_attribute_on_an_instance() -> None:
    """Reading a removed attribute of an instance names the attributes to read instead."""
    defaults = QosDefaults(provizio_dds.Int32PubSubType)
    message = _attribute_error(lambda: defaults.keep_last_history_depth)
    expect("datareader_keep_last_history_depth" in message,
           f"no migration guidance in {message!r}")


def test_unknown_attributes() -> None:
    """A name that never existed gets Python's usual message, on the class and on an instance."""
    message = _attribute_error(lambda: QosDefaults.no_such_default)
    expect(message == "type object 'QosDefaults' has no attribute 'no_such_default'",
           f"class: {message!r}")
    message = _attribute_error(lambda: QosDefaults(provizio_dds.Int32PubSubType).no_such_default)
    expect(message == "'QosDefaults' object has no attribute 'no_such_default'",
           f"instance: {message!r}")


def test_assigning_a_current_attribute() -> None:
    """Assigning an attribute that was not removed works as on any class."""
    original = QosDefaults.datareader_keep_last_history_depth_per_type
    try:
        QosDefaults.datareader_keep_last_history_depth_per_type = {None: 7}
        depth = QosDefaults(provizio_dds.Int32PubSubType).datareader_keep_last_history_depth
        expect(depth == 7, f"the assigned per-type dict was not used: depth {depth}")
    finally:
        QosDefaults.datareader_keep_last_history_depth_per_type = original


def test_per_type_lookup_and_fallback() -> None:
    """A type with an entry of its own gets it; any other type gets the None entry."""
    per_type = QosDefaults.datawriter_keep_last_history_depth_per_type
    per_type[provizio_dds.Int32PubSubType] = 11
    try:
        own = QosDefaults(provizio_dds.Int32PubSubType).datawriter_keep_last_history_depth
        other = QosDefaults(provizio_dds.Int64PubSubType).datawriter_keep_last_history_depth
        expect(own == 11, f"the type's own entry was not used: {own}")
        expect(other == per_type[None], f"the fallback is {other}, expected {per_type[None]}")
    finally:
        del per_type[provizio_dds.Int32PubSubType]


_TESTS: List[Callable[[], None]] = [
    test_removed_attributes_on_the_class,
    test_removed_attribute_on_an_instance,
    test_unknown_attributes,
    test_assigning_a_current_attribute,
    test_per_type_lookup_and_fallback,
]


def main() -> int:
    """Runs every test, reporting each."""
    try:
        for test in _TESTS:
            failures_before = len(_failures)
            test()
            print(f"{test.__name__}: {'PASS' if len(_failures) == failures_before else 'FAIL'}")
    except Exception:  # noqa: BLE001 -- surface any unexpected error as a failure
        traceback.print_exc()
        return 1
    return 0 if not _failures else 1


if __name__ == "__main__":
    sys.exit(main())
