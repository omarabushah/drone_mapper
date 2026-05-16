# Invoked by FetchContent PATCH_COMMAND (and directly for already-downloaded source).
# Delegates to the Python script so brace-counting is reliable.
execute_process(
    COMMAND python3
        "${CMAKE_CURRENT_LIST_DIR}/patch_mp_units_gcc11.py"
        "${SOURCE_DIR}"
    RESULT_VARIABLE _rc
)
if(NOT _rc EQUAL 0)
    message(FATAL_ERROR "mp-units GCC-11 patch failed (exit ${_rc})")
endif()
