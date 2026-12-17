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

"""Make the Python module find its own fixed-size array types, not Fast-DDS-python's.

A fixed-size array member of a generated type (`std::array<uint8_t, 16>` for
`UUID.uuid`) is wrapped as a Python class by an `%template` in the type's `.i`
file. When a member is set from such an object, SWIG recognises it by looking its
type up by name -- `std::array<unsigned char,16 > *` -- in the type table that
every SWIG module of the process shares. Fast-DDS-python's module, loaded first,
registers the same C++ type under that name for its own purposes (`KeyHash_t`),
so the lookup finds its entry rather than this module's, the object is not
recognised as the array it is, and the setter refuses it ("Wrong number or type
of arguments"). Only a list, a tuple or bytes would then do.

This script finds every `std::array` the `.i` files instantiate and emits, for
each, a SWIG fragment that pins the module's lookup of that type to the
module's own descriptor (a specialization of `swig::traits_info`). The output is
appended after the `%include`s of the bundled `.i` file, where the template it
specializes is declared and no wrapper has used it yet.

Usage:
    detect_swig_array_templates.py --output <FILE> <.i files...>
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path


# `%template(uint8_t_16_array) std::array<uint8_t,16>;`
_ARRAY_TEMPLATE_RE = re.compile(
    r"^%template\(\s*[A-Za-z_]\w*\s*\)\s*(?P<type>std::array\s*<[^;]+>)\s*;", re.MULTILINE
)


def find_array_types(interface_text: str) -> dict[str, str]:
    """
    Returns the `std::array` types a generated `.i` file instantiates as Python classes.

    `std::array<uint8_t,16>` and `std::array<uint8_t, 16>` are one type, whose lookup can be
    specialized only once, so types are told apart by their spelling without any whitespace. That
    is not a spelling to emit, though: it makes `unsignedchar` of `unsigned char`.

    :param interface_text: The content of the `.i` file.
    :return: Each type's spelling without whitespace, mapped to the first one a `%template`
             directive uses for it, runs of whitespace collapsed.
    """
    array_types: dict[str, str] = {}
    for match in _ARRAY_TEMPLATE_RE.finditer(interface_text):
        words = match.group("type").split()
        array_types.setdefault("".join(words), " ".join(words))
    return array_types


def lookup_fragment(array_type: str, index: int) -> str:
    """
    Returns the SWIG text pinning the module's lookup of one array type to its own descriptor.

    :param array_type: The array type, as an `%template` directive spells it.
    :param index: A number distinguishing this fragment's name from the others'.
    :return: The fragment's definition and its use.
    """
    name = f"provizio_dds_local_array_lookup_{index}"
    return (
        f'%fragment("{name}", "header") {{\n'
        f"namespace swig {{\n"
        f"template <> struct traits_info<{array_type} > {{\n"
        f"    static swig_type_info *type_info() {{ return $descriptor({array_type} *); }}\n"
        f"}};\n"
        f"}}\n"
        f"}}\n"
        f'%fragment("{name}");\n'
    )


def main() -> int:
    """Writes the lookup fragments for the array types of the given `.i` files."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output",
        required=True,
        type=Path,
        help="File to write the SWIG fragments to (overwritten; empty if there are no arrays).",
    )
    parser.add_argument("idl_files", nargs="+", type=Path, help="The .i files to scan.")
    args = parser.parse_args()

    array_types: dict[str, str] = {}
    for interface_path in args.idl_files:
        interface_text = interface_path.read_text(encoding="utf-8", errors="replace")
        for key, array_type in find_array_types(interface_text).items():
            array_types.setdefault(key, array_type)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", encoding="utf-8") as out:
        for index, key in enumerate(sorted(array_types)):
            out.write(lookup_fragment(array_types[key], index))
    return 0


if __name__ == "__main__":
    sys.exit(main())
