# Fails when a library of the vehicle defines a symbol of the simulation: a plant, the wheeled body, the surface contact
# or the tire. Fails also when it defines or uses a symbol of the physics engine MuJoCo. These libraries run on the
# vehicle, so they must link without the simulation.
# Inputs: NM (the nm tool), LIBRARY (the library archive).
function(read_symbols result)
  execute_process(
    COMMAND ${NM} -C ${ARGN} ${LIBRARY}
    OUTPUT_VARIABLE symbols
    RESULT_VARIABLE status)
  if(NOT status EQUAL 0)
    message(FATAL_ERROR "nm failed on ${LIBRARY}")
  endif()
  set(${result} "${symbols}" PARENT_SCOPE)
endfunction()

set(problems "")
read_symbols(defined --defined-only)
string(REGEX MATCHALL "[^\n]*(AckermannPlant|SkidSteerPlant|WheeledBody|step_wheeled_body|contact_frame|TractionCurve)[^\n]*"
       found "${defined}")
list(LENGTH found count)
if(count GREATER 0)
  list(GET found 0 first)
  string(APPEND problems "${LIBRARY} defines ${count} simulation symbols, for example:\n${first}\n")
endif()

read_symbols(all)
string(REGEX MATCHALL "[^\n]* mj[a-zA-Z]*_[^\n]*" found "${all}")
list(LENGTH found count)
if(count GREATER 0)
  list(GET found 0 first)
  string(APPEND problems "${LIBRARY} uses ${count} symbols of MuJoCo, for example:\n${first}\n")
endif()
if(problems)
  message(FATAL_ERROR "${problems}")
endif()
