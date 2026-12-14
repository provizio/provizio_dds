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

# Defines provizio_dds_write_swig_main_i(), which builds the bundled SWIG
# interface file that combines every per-type IDL `.i` into a single Python
# module.
#
# Responsibilities:
#   1. Strip `%module ...` directives from each per-type `.i` file in place,
#      since the bundled file declares a single top-level %module.
#   2. Prepend `%ignore` directives for any constants that would otherwise
#      collide in the flattened SWIG-Python namespace. The detection happens
#      in detect_swig_dup_constants.py — see that file for background on why
#      duplicates appear with Fast-DDS-Gen v4 output.
#   3. Prepend `%ignore` directives for every moving overload -- the moving
#      member setters (`void fields(std::vector<PointField>&& _fields)`) and
#      constructors -- spelled as the header declares them. The generated `.i`
#      files ignore these under another spelling, which SWIG does not match
#      whenever the parameter's type lives in the struct's own namespace, and an
#      overload then wrapped frees the Python object passed to it -- see
#      detect_swig_rvalue_overloads.py.
#   4. Emit a top-level %module declaration and the list of `%include`s.
#   5. Append, after those, a fragment for every fixed-size array type the
#      `.i` files instantiate, pinning the module's lookup of that type to its
#      own descriptor: looked up by name, it can find Fast-DDS-python's entry
#      for the same C++ type instead, and a member setter then refuses the
#      module's own array objects -- see detect_swig_array_templates.py.
#
# Steps 2, 3 and 5 need a real parser because semicolons inside C++ declarations
# collide with CMake's list separator if you try to do the scanning in pure
# CMake regex.

# Capture this file's directory at include time so the function can locate
# the sibling Python helper regardless of the caller's current list dir.
set(_PROVIZIO_DDS_SWIG_MAIN_I_DIR "${CMAKE_CURRENT_LIST_DIR}")

function(provizio_dds_write_swig_main_i)
    set(_options "")
    set(_one_value_args OUTPUT MODULE_NAME IDLS_ROOT PYTHON3_EXECUTABLE)
    set(_multi_value_args IDL_FILES)
    cmake_parse_arguments(_ARG "${_options}" "${_one_value_args}" "${_multi_value_args}" ${ARGN})

    foreach(_required IN ITEMS OUTPUT MODULE_NAME IDLS_ROOT PYTHON3_EXECUTABLE)
        if(NOT _ARG_${_required})
            message(FATAL_ERROR "provizio_dds_write_swig_main_i: ${_required} is required")
        endif()
    endforeach()
    if(NOT _ARG_IDL_FILES)
        message(FATAL_ERROR "provizio_dds_write_swig_main_i: IDL_FILES is required and must not be empty")
    endif()

    list(SORT _ARG_IDL_FILES)

    # The helpers run here, at configure time, so a change to any of them must configure again.
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
        "${_PROVIZIO_DDS_SWIG_MAIN_I_DIR}/detect_swig_dup_constants.py"
        "${_PROVIZIO_DDS_SWIG_MAIN_I_DIR}/detect_swig_rvalue_overloads.py"
        "${_PROVIZIO_DDS_SWIG_MAIN_I_DIR}/detect_swig_array_templates.py")

    set(_ignores_file "${CMAKE_CURRENT_BINARY_DIR}/swig_dup_constants_ignores.i")
    set(_detect_script "${_PROVIZIO_DDS_SWIG_MAIN_I_DIR}/detect_swig_dup_constants.py")
    execute_process(
        COMMAND "${_ARG_PYTHON3_EXECUTABLE}" "${_detect_script}"
            --idls-root "${_ARG_IDLS_ROOT}"
            --output "${_ignores_file}"
            ${_ARG_IDL_FILES}
        RESULT_VARIABLE _detect_rc
        OUTPUT_VARIABLE _detect_stdout
        ERROR_VARIABLE _detect_stderr
    )
    if(NOT _detect_rc EQUAL 0)
        message(FATAL_ERROR
            "detect_swig_dup_constants.py failed (exit ${_detect_rc}):\n"
            "stdout: ${_detect_stdout}\n"
            "stderr: ${_detect_stderr}")
    endif()

    set(_rvalue_ignores_file "${CMAKE_CURRENT_BINARY_DIR}/swig_rvalue_overloads_ignores.i")
    set(_rvalue_script "${_PROVIZIO_DDS_SWIG_MAIN_I_DIR}/detect_swig_rvalue_overloads.py")
    execute_process(
        COMMAND "${_ARG_PYTHON3_EXECUTABLE}" "${_rvalue_script}"
            --output "${_rvalue_ignores_file}"
            ${_ARG_IDL_FILES}
        RESULT_VARIABLE _rvalue_rc
        OUTPUT_VARIABLE _rvalue_stdout
        ERROR_VARIABLE _rvalue_stderr
    )
    if(NOT _rvalue_rc EQUAL 0)
        message(FATAL_ERROR
            "detect_swig_rvalue_overloads.py failed (exit ${_rvalue_rc}):\n"
            "stdout: ${_rvalue_stdout}\n"
            "stderr: ${_rvalue_stderr}")
    endif()

    set(_array_lookups_file "${CMAKE_CURRENT_BINARY_DIR}/swig_array_lookups.i")
    set(_array_script "${_PROVIZIO_DDS_SWIG_MAIN_I_DIR}/detect_swig_array_templates.py")
    execute_process(
        COMMAND "${_ARG_PYTHON3_EXECUTABLE}" "${_array_script}"
            --output "${_array_lookups_file}"
            ${_ARG_IDL_FILES}
        RESULT_VARIABLE _array_rc
        OUTPUT_VARIABLE _array_stdout
        ERROR_VARIABLE _array_stderr
    )
    if(NOT _array_rc EQUAL 0)
        message(FATAL_ERROR
            "detect_swig_array_templates.py failed (exit ${_array_rc}):\n"
            "stdout: ${_array_stdout}\n"
            "stderr: ${_array_stderr}")
    endif()

    file(WRITE "${_ARG_OUTPUT}" "%module ${_ARG_MODULE_NAME}\n\n")
    foreach(_prepended IN ITEMS "${_ignores_file}" "${_rvalue_ignores_file}")
        if(EXISTS "${_prepended}")
            file(READ "${_prepended}" _prepended_content)
            if(_prepended_content)
                file(APPEND "${_ARG_OUTPUT}" "${_prepended_content}\n")
            endif()
        endif()
    endforeach()

    foreach(_idl IN LISTS _ARG_IDL_FILES)
        file(READ "${_idl}" _idl_content)
        string(REPLACE "%module" "//" _idl_content "${_idl_content}")
        file(WRITE "${_idl}" "${_idl_content}")
        # Quote the path so SWIG treats it as a single token even when the
        # build / source tree path contains spaces (common on Windows under
        # C:\Users\<Name>\...). Without quotes, an unquoted path with spaces
        # would be parsed as multiple arguments and %include would fail.
        file(APPEND "${_ARG_OUTPUT}" "%include \"${_idl}\"\n")
    endforeach()

    # After the %includes: the fragments specialize a template std_array.i declares, and must
    # precede the wrappers that use it, which SWIG emits after all of this file's header code.
    file(READ "${_array_lookups_file}" _array_lookups_content)
    if(_array_lookups_content)
        file(APPEND "${_ARG_OUTPUT}" "\n${_array_lookups_content}")
    endif()
endfunction()
