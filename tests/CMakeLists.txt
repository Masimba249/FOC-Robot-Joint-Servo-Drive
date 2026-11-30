# Host unit tests (Unity-compatible, see unit/unity_lite.h). Run with ctest.

function(foc_unit_test name)
    add_executable(${name} unit/${name}.c)
    target_include_directories(${name} PRIVATE unit)
    target_link_libraries(${name} PRIVATE ${ARGN})
    target_compile_options(${name} PRIVATE -Wall -Wextra)
    add_test(NAME ${name} COMMAND ${name})
endfunction()

foc_unit_test(test_control foc_control foc_common)
foc_unit_test(test_app foc_app_core)
foc_unit_test(test_canopen foc_app_core)
foc_unit_test(test_boot foc_boot_logic)
foc_unit_test(test_drivers_pure foc_common)
target_include_directories(test_drivers_pure PRIVATE ${CMAKE_SOURCE_DIR}/firmware/drivers)

# Shared library for the Python model-in-the-loop simulation (tests/sim).
add_library(servo_sim SHARED sim/sim_api.c)
target_link_libraries(servo_sim PRIVATE foc_app_core)
set_target_properties(servo_sim PROPERTIES POSITION_INDEPENDENT_CODE ON)
foreach(lib foc_common foc_control foc_canopen foc_services foc_app_core)
    set_target_properties(${lib} PROPERTIES POSITION_INDEPENDENT_CODE ON)
endforeach()
