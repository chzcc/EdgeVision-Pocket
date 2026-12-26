execute_process(COMMAND "${APP}" "${INPUT}" RESULT_VARIABLE code
                OUTPUT_VARIABLE out ERROR_VARIABLE err TIMEOUT 7)
string(STRIP "${err}" err)
if(NOT "${code}" STREQUAL "2" OR NOT "${out}" STREQUAL ""
   OR NOT "${err}" STREQUAL "Expected a regular offline log file")
    message(FATAL_ERROR "Expected missing file rejection, got ${code}: ${out} ${err}")
endif()
message(STATUS "Expected file rejection verified (exit 2)")
