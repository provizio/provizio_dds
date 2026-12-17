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

"""Keep the moving overloads of the generated types out of the Python module.

Every member of a Fast-DDS-Gen type has two setters, one copying its argument
(`void fields(const std::vector<PointField>& _fields)`) and one moving it
(`void fields(std::vector<PointField>&& _fields)`), and every type has a copying
and a moving constructor. The `.i` file generated beside each type asks SWIG to
leave the moving ones out, but it names the parameter type with its namespace
(`std::vector<sensor_msgs::msg::PointField>&&`, `sensor_msgs::msg::PointCloud2&&`),
while the header spells it as declared, relative to the enclosing namespace
(`std::vector<PointField>&&`, `PointCloud2&&`). SWIG matches an `%ignore` against
the declaration as written, so for every member whose type lives in its struct's
own namespace -- `PointCloud2.fields`, `Pose.position`, `CameraInfo.k`, ... --
and for every constructor, the `%ignore` matches nothing and the moving overload
is wrapped. From Python, a moving setter takes ownership of its argument: an
object the caller owns is freed by the call, so its next use reads freed memory
(a segmentation fault), and one the caller borrowed from another message raises
"cannot release ownership as memory is not owned". A moving constructor would do
the same to the message it is given whenever SWIG prefers it to the copying one.

This script scans the header paired with each `.i` file and emits an `%ignore`
for every moving setter and moving constructor, spelled exactly as the header
declares it. The copying overloads remain, and take every argument the moving
ones did: an object of the type, one borrowed from another message, or a Python
sequence for a sequence or array member.

It fails, rather than emitting less, if the scan cannot account for every moving
overload a header declares -- it finds fewer than a plain search for them does (a
parameter it cannot match included), attributes one to a class the generated `.i`
file does not name, or finds no header beside a `.i` file binding classes:
Fast-DDS-Gen's output would then have changed shape, and a silent shortfall would
put the crash back.

Usage:
    detect_swig_rvalue_overloads.py --output <FILE> <.i files...>
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path
from typing import Iterator, NamedTuple


# The tokens that open or close a scope, and the moving overloads themselves, in the
# order they are tried at each position. A moving setter is a `void` function of one
# parameter named after the member with a leading underscore, taken by rvalue
# reference: `void position(Point&& _position)`. A moving constructor takes its own
# class by rvalue reference: `PointCloud2(PointCloud2&& x) noexcept`.
_TOKEN_RE = re.compile(
    r"""
    (?P<setter>\bvoid\s+(?P<member>[A-Za-z_]\w*)\s*\(\s*
        (?P<type>[^;{}()&]+?)\s*&&\s*_(?P=member)\s*\))
    | (?P<constructor>\b(?P<constructed>[A-Za-z_]\w*)\s*\(\s*(?P=constructed)\s*&&
        \s*[A-Za-z_]\w*\s*\))
    | (?P<namespace>\bnamespace\s+(?P<namespace_name>[A-Za-z_]\w*)\s*\{)
    | (?P<class>\b(?:class|struct)\s+(?:[A-Za-z_]\w*\s+)*?(?P<class_name>[A-Za-z_]\w*)
        \s*(?:final\s*)?(?::[^;{]*)?\{)
    | (?P<open>\{)
    | (?P<close>\})
    """,
    re.VERBOSE,
)

# Comments, string literals and character literals, removed before scanning so that a brace, a
# quote or a keyword inside one cannot open or close a scope or a string.
_NOISE_RE = re.compile(
    r'//[^\n]*|/\*.*?\*/|"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\\n])*\'', re.DOTALL
)

# Deliberately looser than the patterns of _TOKEN_RE, for counting what they should
# find: any `void` function of a single parameter taken by rvalue reference, whatever
# that parameter is named, and any function taking its own name by rvalue reference.
# Assignment operators, which take their class by rvalue reference too, are neither.
_LOOSE_SETTER_RE = re.compile(r"\bvoid\s+[A-Za-z_]\w*\s*\(\s*[^;{}()&]+?&&\s*[A-Za-z_]\w*\s*\)")
_LOOSE_CONSTRUCTOR_RE = re.compile(r"\b([A-Za-z_]\w*)\s*\(\s*\1\s*&&\s*[A-Za-z_]\w*\s*\)")
# Any function but an assignment operator taking a single rvalue reference it does not name,
# which neither pattern of _TOKEN_RE can recognise: counted so that one fails the run.
_LOOSE_UNNAMED_RE = re.compile(r"\b(?!operator\b)[A-Za-z_]\w*\s*\(\s*[^;{}()&]+?&&\s*\)")

# `%ignore` directives for moving overloads as the generated `.i` files write them:
# `%ignore sensor_msgs::msg::PointCloud2::fields(std::vector<...>&&);`.
_GENERATED_IGNORE_RE = re.compile(
    r"^%ignore\s+(?P<scope>(?:[A-Za-z_]\w*::)+)(?P<member>[A-Za-z_]\w*)\s*\([^;]*&&\s*\)\s*;",
    re.MULTILINE,
)


class MovingOverload(NamedTuple):
    """A moving member setter or moving constructor declared in a generated header."""

    owner: str
    """The fully qualified name of the class declaring it."""
    name: str
    """The name of the member it sets, or of the class, for a constructor."""
    parameter_type: str
    """The parameter type as the header spells it, without the trailing `&&`."""

    def ignore_directive(self) -> str:
        """Returns the SWIG `%ignore` directive that keeps this overload out of the module."""
        return f"%ignore {self.owner}::{self.name}({self.parameter_type}&&);"


def _normalize_whitespace(text: str) -> str:
    """Collapses each run of whitespace into a single space."""
    return " ".join(text.split())


def find_moving_overloads(header_text: str) -> Iterator[MovingOverload]:
    """
    Yields every moving member setter and moving constructor of every class of a generated header.

    :param header_text: The content of the header.
    :return: The overloads, in declaration order.
    """
    code = _NOISE_RE.sub(" ", header_text)
    # One entry per open brace: the name it adds to the qualified name of what it
    # encloses, or None for a brace that adds none (a function body, an initializer).
    scopes: list[str | None] = []
    for token in _TOKEN_RE.finditer(code):
        names = [name for name in scopes if name]
        if token.group("setter"):
            if names:
                yield MovingOverload(
                    "::".join(names),
                    token.group("member"),
                    _normalize_whitespace(token.group("type")),
                )
        elif token.group("constructor"):
            constructed = token.group("constructed")
            # Only a constructor of the innermost class, which names it.
            if names and scopes and scopes[-1] == constructed:
                yield MovingOverload("::".join(names), constructed, constructed)
        elif token.group("namespace"):
            scopes.append(token.group("namespace_name"))
        elif token.group("class"):
            scopes.append(token.group("class_name"))
        elif token.group("open"):
            scopes.append(None)
        elif scopes:
            scopes.pop()


def count_moving_overloads(header_text: str) -> int:
    """
    Counts the moving overloads a generated header declares, whatever class declares them.

    :param header_text: The content of the header.
    :return: The number of declarations, for checking that find_moving_overloads missed none.
    """
    code = _NOISE_RE.sub(" ", header_text)
    return (
        len(_LOOSE_SETTER_RE.findall(code))
        + len(_LOOSE_CONSTRUCTOR_RE.findall(code))
        + len(_LOOSE_UNNAMED_RE.findall(code))
    )


def find_generated_ignore_owners(interface_text: str) -> set[str]:
    """
    Returns the classes whose moving overloads a generated `.i` file asks SWIG to ignore.

    :param interface_text: The content of the `.i` file.
    :return: The fully qualified class names.
    """
    return {
        match.group("scope")[: -len("::")]
        for match in _GENERATED_IGNORE_RE.finditer(interface_text)
    }


def main() -> int:
    """Writes the `%ignore` directives for the headers of the given `.i` files."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output",
        required=True,
        type=Path,
        help="File to write %%ignore directives to (overwritten).",
    )
    parser.add_argument(
        "idl_files",
        nargs="+",
        type=Path,
        help="The .i files whose corresponding .hpp files should be scanned.",
    )
    args = parser.parse_args()

    directives: set[str] = set()
    problems: list[str] = []
    for interface_path in sorted(path.resolve() for path in args.idl_files):
        header_path = interface_path.with_suffix(".hpp")
        interface_text = interface_path.read_text(encoding="utf-8", errors="replace")
        known_owners = find_generated_ignore_owners(interface_text)
        if not header_path.is_file():
            # Skipping it would leave every moving overload of the classes the .i file binds
            # wrapped. A .i file binding none (it ignores no overload) has nothing to scan.
            if known_owners:
                problems.append(
                    f"{interface_path}: binds {', '.join(sorted(known_owners))}, but has no header "
                    f"{header_path.name} beside it to scan"
                )
            continue
        header_text = header_path.read_text(encoding="utf-8", errors="replace")
        overloads = list(find_moving_overloads(header_text))
        directives.update(overload.ignore_directive() for overload in overloads)

        # An overload outside every class (an unbalanced brace) or of a shape the scan
        # does not know (a parameter not named after its member) is counted, not found.
        declared = count_moving_overloads(header_text)
        if len(overloads) != declared:
            problems.append(
                f"{header_path}: declares {declared} moving overloads, but only "
                f"{len(overloads)} were recognised inside a class"
            )
        # An overload attributed to the wrong scope would be ignored under a name SWIG
        # never sees. The generated .i file names every class it binds, so each owner
        # found here must be one of them.
        for overload in overloads:
            if overload.owner not in known_owners:
                problems.append(
                    f"{header_path}: {overload.name} was attributed to {overload.owner}, "
                    f"which {interface_path.name} does not bind"
                )

    if problems:
        print(
            "detect_swig_rvalue_overloads.py: could not account for every moving overload "
            "-- Fast-DDS-Gen's output has likely changed shape, and an overload left out of "
            "the %ignore list frees the Python object passed to it:\n  "
            + "\n  ".join(problems),
            file=sys.stderr,
        )
        return 1

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", encoding="utf-8") as out:
        for directive in sorted(directives):
            out.write(directive + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
