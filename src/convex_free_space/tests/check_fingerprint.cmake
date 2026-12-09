execute_process(COMMAND "${EXECUTABLE}" OUTPUT_FILE "${OUTPUT}" RESULT_VARIABLE result)
if(NOT result EQUAL 0)
    message(FATAL_ERROR "Fingerprint executable failed: ${result}")
endif()
execute_process(COMMAND "${CMAKE_COMMAND}" -E compare_files "${EXPECTED}" "${OUTPUT}"
                RESULT_VARIABLE different)
if(NOT different EQUAL 0)
    message(FATAL_ERROR "Extraction behavior changed; compare ${EXPECTED} and ${OUTPUT}")
endif()
