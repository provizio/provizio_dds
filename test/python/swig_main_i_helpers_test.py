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
"""Tests of the helpers cmake/python_bindings/swig_main_i.cmake runs, on synthetic sources.

detect_swig_rvalue_overloads.py reads the headers Fast-DDS-Gen writes beside each `.i` file
and emits an `%ignore` for every moving member setter and moving constructor, spelled as the
header declares it. These
cases pin how it reads scopes (namespaces, several classes in one header, braces inside comments
and strings) and that it fails the configure, rather than emitting less, when it cannot account
for every moving overload a header declares. detect_swig_array_templates.py emits, for every
fixed-size array the `.i` files instantiate, a fragment pinning the module's lookup of that type
to its own descriptor. That the resulting bindings hold no moving overload, and take their own
array objects, is tested on the real types by python_swig_member_setters_test.py.

Usage: swig_main_i_helpers_test.py <directory of the helpers (cmake/python_bindings)>"""

import importlib.util
import subprocess
import sys
import tempfile
import traceback
from pathlib import Path
from types import ModuleType
from typing import Callable, Dict, List, Optional

_failures: List[str] = []

# A header shaped as Fast-DDS-Gen writes them: two classes in one namespace (a service's
# request and response), each with a member of a type from the same namespace, which the
# header spells unqualified, and one from another namespace, which it spells qualified.
_SERVICE_HEADER = """
namespace pkg {
namespace srv {
namespace call_Request_Constants {
const uint8_t MODE = 1; // a brace in a comment: {
} // namespace call_Request_Constants

class call_Request
{
public:
    eProsima_user_DllExport call_Request()
    {
        const char* text = "a brace in a string: }";
    }

    eProsima_user_DllExport call_Request(
            call_Request&& x) noexcept
    {
    }

    eProsima_user_DllExport call_Request& operator =(
            call_Request&& x) noexcept
    {
        return *this;
    }

    eProsima_user_DllExport void target(
            const Target& _target)
    {
        m_target = _target;
    }

    eProsima_user_DllExport void target(
            Target&& _target)
    {
        m_target = std::move(_target);
    }

    /* A moving setter in a comment is not one: void ghost(Ghost&& _ghost) */
    eProsima_user_DllExport void header(
            std_msgs::msg::Header&& _header)
    {
        m_header = std::move(_header);
    }

private:
    Target m_target;
};

class call_Response
{
public:
    eProsima_user_DllExport void items(
            std::vector<Item>&& _items)
    {
        m_items = std::move(_items);
    }
};

} // namespace srv
} // namespace pkg
"""

# The `.i` file generated beside it: it names both classes, spelling every type qualified.
_SERVICE_INTERFACE = """
%ignore pkg::srv::call_Request::call_Request(pkg::srv::call_Request&&);
%ignore pkg::srv::call_Request::target(pkg::srv::Target&&);
%ignore pkg::srv::call_Request::header(std_msgs::msg::Header&&);
%ignore pkg::srv::call_Response::items(std::vector<pkg::srv::Item>&&);
"""


def expect(condition: bool, description: str) -> bool:
    """Records a failure unless the condition holds, and returns the condition."""
    if not condition:
        print(f"FAIL: {description}")
        _failures.append(description)
    return condition


def _load_script(script_path: Path) -> ModuleType:
    """Imports a helper under test as a module."""
    spec = importlib.util.spec_from_file_location(script_path.stem, script_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _run_script(
    script_path: Path, header: Optional[str], *interfaces: str
) -> subprocess.CompletedProcess:
    """Runs a helper on `.i` files, the first of them with the given generated header beside it
    (none if None), in a directory of their own, and returns its completed process with its output
    file's content as `output_text`."""
    with tempfile.TemporaryDirectory() as directory:
        interface_paths = [Path(directory) / f"call_{i}.i" for i in range(len(interfaces))]
        for interface_path, interface in zip(interface_paths, interfaces):
            interface_path.write_text(interface, encoding="utf-8")
        if header is not None:
            interface_paths[0].with_suffix(".hpp").write_text(header, encoding="utf-8")
        output_path = Path(directory) / "ignores.i"
        result = subprocess.run(
            [sys.executable, str(script_path), "--output", str(output_path)]
            + [str(interface_path) for interface_path in interface_paths],
            capture_output=True,
            text=True,
            check=False,
        )
        result.output_text = output_path.read_text() if output_path.exists() else None
        return result


def test_scopes(script: ModuleType, script_path: Path) -> None:
    """Each moving overload is ignored under its own class, spelled as its header declares it."""
    del script_path
    directives = [
        overload.ignore_directive()
        for overload in script.find_moving_overloads(_SERVICE_HEADER)
    ]
    expected = [
        "%ignore pkg::srv::call_Request::call_Request(call_Request&&);",
        "%ignore pkg::srv::call_Request::target(Target&&);",
        "%ignore pkg::srv::call_Request::header(std_msgs::msg::Header&&);",
        "%ignore pkg::srv::call_Response::items(std::vector<Item>&&);",
    ]
    expect(directives == expected, f"directives: expected {expected}, got {directives}")


def test_writes_directives(script: ModuleType, script_path: Path) -> None:
    """The script writes one directive a line, and succeeds, when it accounts for every setter."""
    del script
    result = _run_script(script_path, _SERVICE_HEADER, _SERVICE_INTERFACE)
    expect(result.returncode == 0, f"exit {result.returncode}, stderr: {result.stderr}")
    expect(
        result.output_text is not None
        and "%ignore pkg::srv::call_Response::items(std::vector<Item>&&);"
        in result.output_text.splitlines(),
        f"output: {result.output_text!r}",
    )


def test_fails_on_setter_outside_a_class(script: ModuleType, script_path: Path) -> None:
    """A moving setter the scan cannot place in a class fails the run instead of being dropped."""
    del script
    header = _SERVICE_HEADER + "\nvoid orphan(\n        Thing&& _orphan)\n{\n}\n"
    result = _run_script(script_path, header, _SERVICE_INTERFACE)
    expect(result.returncode != 0, "the run succeeded although a setter was left unscoped")
    expect("recognised inside a class" in result.stderr, f"stderr says: {result.stderr}")


def test_fails_on_unknown_setter_shape(script: ModuleType, script_path: Path) -> None:
    """A moving setter whose parameter is not named after its member fails the run."""
    del script
    header = _SERVICE_HEADER.replace("Target&& _target)", "Target&& value)", 1)
    result = _run_script(script_path, header, _SERVICE_INTERFACE)
    expect(result.returncode != 0, "the run succeeded although a setter was not recognised")
    expect("recognised inside a class" in result.stderr, f"stderr says: {result.stderr}")


def test_fails_on_unbound_owner(script: ModuleType, script_path: Path) -> None:
    """A setter attributed to a class the `.i` file does not bind fails the run."""
    del script
    interface = "\n".join(
        line for line in _SERVICE_INTERFACE.splitlines() if "call_Response" not in line
    )
    result = _run_script(script_path, _SERVICE_HEADER, interface)
    expect(result.returncode != 0, "the run succeeded although an owner is unknown to the .i")
    expect("does not bind" in result.stderr, f"stderr does not say why: {result.stderr}")


def test_character_literals_are_not_strings(script: ModuleType, script_path: Path) -> None:
    """A quote or a brace in a character literal neither opens a string nor a scope."""
    del script_path
    header = _SERVICE_HEADER.replace(
        "namespace call_Request_Constants {",
        "namespace call_Request_Constants {\nconst char QUOTE = '\"';\nconst char BRACE = '{';", 1)
    names = [overload.name for overload in script.find_moving_overloads(header)]
    expected = ["call_Request", "target", "header", "items"]
    expect(names == expected, f"overloads found: expected {expected}, got {names}")


def test_fails_on_unnamed_rvalue_parameter(script: ModuleType, script_path: Path) -> None:
    """A moving overload whose parameter has no name, which the scan cannot match, fails the run."""
    del script
    header = _SERVICE_HEADER.replace("call_Request&& x) noexcept", "call_Request&&) noexcept", 1)
    result = _run_script(script_path, header, _SERVICE_INTERFACE)
    expect(result.returncode != 0, "the run succeeded although an overload was not recognised")
    expect("recognised inside a class" in result.stderr, f"stderr says: {result.stderr}")


def test_fails_on_missing_header(script: ModuleType, script_path: Path) -> None:
    """A `.i` file binding classes whose header is not beside it fails the run instead of being
    skipped, which would leave every moving overload of those classes wrapped."""
    del script
    result = _run_script(script_path, None, _SERVICE_INTERFACE)
    expect(result.returncode != 0, "the run succeeded although the header was missing")
    expect("no header" in result.stderr, f"stderr says: {result.stderr}")


def test_array_types(script: ModuleType, script_path: Path) -> None:
    """Every std::array an `.i` file instantiates is found once, however it is spaced, under a
    readable spelling: one that still separates the words of a type such as `unsigned char`."""
    del script_path
    interface = (
        "%template(uint8_t_16_array) std::array<uint8_t,16>;\n"
        "%template(double_9_array) std::array< double, 9 >;\n"
        "%template(double_9_array_again) std::array<double,9>;\n"
        "%template(uchar_4_array) std::array<unsigned  char,4>;\n"
        "%template(PointField_vector) std::vector<sensor_msgs::msg::PointField>;\n"
        "// %template(commented_array) std::array<float,3>;\n"
    )
    found = script.find_array_types(interface)
    spellings = sorted(found.values())
    expected = ["std::array< double, 9 >", "std::array<uint8_t,16>", "std::array<unsigned char,4>"]
    expect(spellings == expected, f"array types: expected {expected}, got {spellings}")


def test_array_lookup_fragment(script: ModuleType, script_path: Path) -> None:
    """The fragment specializes the lookup of the array type to the module's own descriptor."""
    result = _run_script(
        script_path, "", "%template(uint8_t_16_array) std::array<uint8_t,16>;\n"
    )
    expect(result.returncode == 0, f"exit {result.returncode}, stderr: {result.stderr}")
    expected = script.lookup_fragment("std::array<uint8_t,16>", 0)
    expect(result.output_text == expected, f"output: {result.output_text!r}")
    for needle in (
        "template <> struct traits_info<std::array<uint8_t,16> >",
        "$descriptor(std::array<uint8_t,16> *)",
        '%fragment("provizio_dds_local_array_lookup_0");',
    ):
        expect(needle in expected, f"the fragment lacks {needle!r}: {expected!r}")


def test_array_spelled_two_ways(script: ModuleType, script_path: Path) -> None:
    """Two `.i` files spacing one array type differently get one fragment between them: two would
    specialize the lookup of that type twice, which does not compile."""
    result = _run_script(
        script_path,
        None,
        "%template(uint8_t_16_array) std::array<uint8_t,16>;\n",
        "%template(uint8_t_16_array) std::array<uint8_t, 16>;\n",
    )
    expect(result.returncode == 0, f"exit {result.returncode}, stderr: {result.stderr}")
    expected = script.lookup_fragment("std::array<uint8_t,16>", 0)
    expect(result.output_text == expected, f"output: {result.output_text!r}")


_RVALUE_OVERLOAD_CASES: Dict[str, Callable[[ModuleType, Path], None]] = {
    "scopes": test_scopes,
    "writes_directives": test_writes_directives,
    "fails_on_setter_outside_a_class": test_fails_on_setter_outside_a_class,
    "fails_on_unknown_setter_shape": test_fails_on_unknown_setter_shape,
    "fails_on_unbound_owner": test_fails_on_unbound_owner,
    "character_literals_are_not_strings": test_character_literals_are_not_strings,
    "fails_on_unnamed_rvalue_parameter": test_fails_on_unnamed_rvalue_parameter,
    "fails_on_missing_header": test_fails_on_missing_header,
}

_ARRAY_TEMPLATE_CASES: Dict[str, Callable[[ModuleType, Path], None]] = {
    "array_types": test_array_types,
    "array_lookup_fragment": test_array_lookup_fragment,
    "array_spelled_two_ways": test_array_spelled_two_ways,
}


def main() -> int:
    """Runs every case against the helpers in the directory named on the command line."""
    if len(sys.argv) != 2:
        print(f"usage: {sys.argv[0]} <cmake/python_bindings>", file=sys.stderr)
        return 1
    helpers = Path(sys.argv[1])
    try:
        for script_name, cases in (
            ("detect_swig_rvalue_overloads.py", _RVALUE_OVERLOAD_CASES),
            ("detect_swig_array_templates.py", _ARRAY_TEMPLATE_CASES),
        ):
            script_path = helpers / script_name
            script = _load_script(script_path)
            for name, case in cases.items():
                failures_before = len(_failures)
                case(script, script_path)
                outcome = "PASS" if len(_failures) == failures_before else "FAIL"
                print(f"{script_name} {name}: {outcome}")
    except Exception:  # noqa: BLE001 -- surface any unexpected error as a failure
        traceback.print_exc()
        return 1
    return 0 if not _failures else 1


if __name__ == "__main__":
    sys.exit(main())
