# Fails when the library uses a symbol that it does not define: the Ada run-time library, for example its heap, its
# exceptions or its secondary stack, or the C library. References between the units of the library are correct.
# Inputs: NM (the nm tool), LIBRARY (the library archive).
execute_process(
  COMMAND ${NM} --undefined-only ${LIBRARY}
  OUTPUT_VARIABLE symbols
  RESULT_VARIABLE result)
if(NOT result EQUAL 0)
  message(FATAL_ERROR "nm failed on ${LIBRARY}")
endif()

string(REGEX MATCHALL " U [^\n]+" undefined "${symbols}")
list(FILTER undefined EXCLUDE REGEX "^ U assured_")
if(undefined)
  message(FATAL_ERROR "${LIBRARY} uses symbols from outside:${undefined}")
endif()
