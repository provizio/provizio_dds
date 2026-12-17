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
"""Subcommand-driven tests for the member setters of the generated message types.

Setting a member from a Python object must copy it and leave the object as it was:
whether the caller owns it (`pose.position(provizio_dds.Point())`) or borrowed it
from another message (`cloud.fields(received.fields())`). A setter wrapped from the
moving C++ overload does neither -- it takes the object's ownership, so an owned
one is freed by the call and its next use reads freed memory, and a borrowed one is
refused with "cannot release ownership as memory is not owned". A fixed-size array
member (UUID.uuid) must also take the module's own array objects, which a type lookup
landing on Fast-DDS-python's same-named type made it refuse. The sweeps go through
every member of every generated type whose value is a wrapped object; the named
cases use the object afterwards, as user code would, and so crash rather than fail
an assertion when the moving overload is back. Each subcommand is its own ctest
entry, so that such a crash cannot take the other cases with it."""

import sys
import traceback
from typing import Any, Callable, Dict, Iterator, List, Tuple

import provizio_dds
import provizio_dds_python_types

_failures: List[str] = []


def expect(condition: bool, description: str) -> bool:
    """Records a failure unless the condition holds, and returns the condition."""
    if not condition:
        print(f"FAIL: {description}")
        _failures.append(description)
    return condition


def _is_wrapped_object(value: Any) -> bool:
    """Returns True for a SWIG proxy of a C++ object, as opposed to a plain Python value."""
    return hasattr(value, "this") and hasattr(value, "thisown")


def _message_types() -> List[Tuple[str, type]]:
    """Returns (name, class) of every generated message type, recognised by its PubSubType."""
    return [
        (name, getattr(provizio_dds_python_types, name))
        for name in sorted(dir(provizio_dds_python_types))
        if isinstance(getattr(provizio_dds_python_types, name), type)
        and hasattr(provizio_dds_python_types, name + "PubSubType")
    ]


def _object_members() -> Iterator[Tuple[str, type, str]]:
    """Yields (type name, class, member name) for every member whose value is a wrapped object."""
    for type_name, message_type in _message_types():
        message = message_type()
        for member in sorted(dir(message_type)):
            if member.startswith("_") or member == "thisown":
                continue
            try:
                value = getattr(message, member)()
            except TypeError:
                continue  # not a getter
            if _is_wrapped_object(value):
                yield type_name, message_type, member


def _copy_of(value: Any) -> Any:
    """Returns a new, Python-owned object equal to the given wrapped one, which the sweeps only
    take from default-constructed messages: a type without a wrapped copy constructor (a fixed
    array of numbers) is default-constructed instead."""
    try:
        return type(value)(value)
    except TypeError:
        return type(value)()


def _same(first: Any, second: Any) -> bool:
    """Compares two member values: element by element for sequences, which have no ==."""
    if type(first).__eq__ is object.__eq__ and hasattr(first, "__len__"):
        return len(first) == len(second) and all(
            _same(first_item, second_item) for first_item, second_item in zip(first, second)
        )
    return first == second


def test_borrowed_sweep() -> None:
    """Every member can be set from the same member of another message, which keeps it.

    The messages are default-constructed, so the value comparison only rules out a setter that
    corrupts; what this sweep pins is that no setter raises on a borrowed object. The named
    cases below pin that a set value is copied."""
    checked = 0
    for type_name, message_type, member in _object_members():
        source, target = message_type(), message_type()
        borrowed = getattr(source, member)()
        try:
            getattr(target, member)(borrowed)
        except Exception as e:  # noqa: BLE001 -- any error is the failure under test
            expect(False, f"{type_name}.{member}(<borrowed>) raised {type(e).__name__}: {e}")
            continue
        expect(
            _same(getattr(target, member)(), getattr(source, member)()),
            f"{type_name}.{member}(<borrowed>) did not copy the value",
        )
        checked += 1
    expect(checked > 0, "found no member whose value is a wrapped object")
    print(f"borrowed_sweep: {checked} members, {'PASS' if not _failures else 'FAIL'}")


def test_owned_sweep() -> None:
    """Every member can be set from an object the caller owns, which stays the caller's.

    As in the borrowed sweep, the values are defaults: what this pins is that no setter takes the
    object's ownership. The named cases below pin that a set value is copied."""
    checked = 0
    for type_name, message_type, member in _object_members():
        # A member value is a view into its message, so the message must outlive the copy.
        source, target = message_type(), message_type()
        owned = _copy_of(getattr(source, member)())
        try:
            getattr(target, member)(owned)
        except Exception as e:  # noqa: BLE001 -- any error is the failure under test
            expect(False, f"{type_name}.{member}(<owned>) raised {type(e).__name__}: {e}")
            continue
        # Checked before anything else touches the object: one the setter took over has
        # been freed already, and reading it would crash the sweep instead of failing it.
        if expect(owned.thisown, f"{type_name}.{member}(<owned>) took the object's ownership"):
            expect(
                _same(getattr(target, member)(), owned),
                f"{type_name}.{member}(<owned>) did not copy the value",
            )
        checked += 1
    expect(checked > 0, "found no member whose value is a wrapped object")
    print(f"owned_sweep: {checked} members, {'PASS' if not _failures else 'FAIL'}")


def test_copy_constructor_sweep() -> None:
    """Every message type can be constructed from another message, which stays its caller's:
    construction copies, whatever overloads SWIG wraps and in whichever order it tries them."""
    checked = 0
    for type_name, message_type in _message_types():
        owned = message_type()
        try:
            copy = message_type(owned)
        except Exception as e:  # noqa: BLE001 -- any error is the failure under test
            expect(False, f"{type_name}(<owned>) raised {type(e).__name__}: {e}")
            continue
        if expect(owned.thisown, f"{type_name}(<owned>) took the object's ownership"):
            expect(copy == owned, f"{type_name}(<owned>) did not copy the value")
        checked += 1
    expect(checked > 0, "found no message type")
    print(f"copy_constructor_sweep: {checked} types, {'PASS' if not _failures else 'FAIL'}")


def test_point_cloud2_fields_owned_vector() -> None:
    """A PointField_vector set as a cloud's fields can still be used, and changed, afterwards."""
    field = provizio_dds.PointField()
    field.name("x")
    field.datatype(provizio_dds.FLOAT32)
    fields = provizio_dds.PointField_vector()
    fields.append(field)
    cloud = provizio_dds.PointCloud2()

    cloud.fields(fields)

    expect(len(fields) == 1, f"the vector has {len(fields)} fields after the call, expected 1")
    expect(fields[0].name() == "x", f"the vector's field is now named '{fields[0].name()}'")
    fields[0].name("renamed")
    expect(
        cloud.fields()[0].name() == "x",
        f"the cloud's field follows the caller's vector: '{cloud.fields()[0].name()}'",
    )
    print(f"point_cloud2_fields_owned_vector: {'PASS' if not _failures else 'FAIL'}")


def test_pose_position_owned_point() -> None:
    """A Point set as a pose's position can still be used, and changed, afterwards."""
    point = provizio_dds.Point()
    point.x(2.5)
    pose = provizio_dds.Pose()

    pose.position(point)

    expect(point.x() == 2.5, f"the point's x is {point.x()} after the call, expected 2.5")
    point.x(7.0)
    expect(
        pose.position().x() == 2.5,
        f"the pose's position follows the caller's point: x={pose.position().x()}",
    )
    print(f"pose_position_owned_point: {'PASS' if not _failures else 'FAIL'}")


_SUBCOMMANDS: Dict[str, Callable[[], None]] = {
    "borrowed_sweep": test_borrowed_sweep,
    "owned_sweep": test_owned_sweep,
    "copy_constructor_sweep": test_copy_constructor_sweep,
    "point_cloud2_fields_owned_vector": test_point_cloud2_fields_owned_vector,
    "pose_position_owned_point": test_pose_position_owned_point,
}


def main() -> int:
    """Runs the subcommand named on the command line."""
    if len(sys.argv) < 2 or sys.argv[1] not in _SUBCOMMANDS:
        print(f"usage: {sys.argv[0]} <{'|'.join(_SUBCOMMANDS)}>", file=sys.stderr)
        return 1
    try:
        _SUBCOMMANDS[sys.argv[1]]()
    except Exception:  # noqa: BLE001 -- surface any unexpected error as a failure
        traceback.print_exc()
        return 1
    return 0 if not _failures else 1


if __name__ == "__main__":
    sys.exit(main())
