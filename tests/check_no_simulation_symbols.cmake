# Fails when the control library defines a symbol of the simulation: a plant, the wheeled body, the surface contact or
# the tire. Guidance and control run on the vehicle, so they must link without the simulation.
# Inputs: NM (the nm tool), LIBRARY (the control library archive).
execute_process(
  COMMAND ${NM} -C --defined-only ${LIBRARY}
  OUTPUT_VARIABLE symbols
  RESULT_VARIABLE result)
if(NOT result EQUAL 0)
  message(FATAL_ERROR "nm failed on ${LIBRARY}")
endif()

string(REGEX MATCHALL "[^\n]*(AckermannPlant|SkidSteerPlant|WheeledBody|step_wheeled_body|contact_frame|TractionCurve)[^\n]*"
       found "${symbols}")
list(LENGTH found count)
if(count GREATER 0)
  list(GET found 0 first)
  message(FATAL_ERROR "the control library defines ${count} simulation symbols, for example:\n${first}")
endif()
