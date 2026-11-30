# ---------------------------------------------------------------------------
# Hardware-independent layers (built for host and target)
# ---------------------------------------------------------------------------
add_library(foc_common STATIC
    common/crc32.c
    common/image_header.c)
target_include_directories(foc_common PUBLIC common)
target_compile_definitions(foc_common PUBLIC ${FW_VERSION_DEFINES})
target_compile_options(foc_common PRIVATE ${FOC_WARNINGS})

add_library(foc_control STATIC
    control/foc_math.c
    control/svpwm.c
    control/pi.c
    control/foc.c
    control/observer.c
    control/cascade.c
    control/trajectory.c
    control/calib.c
    control/servo_core.c)
target_include_directories(foc_control PUBLIC control)
target_compile_options(foc_control PRIVATE ${FOC_WARNINGS})
if(NOT CMAKE_CROSSCOMPILING)
    target_link_libraries(foc_control PUBLIC m)
endif()

add_library(foc_canopen STATIC
    canopen/co_od.c
    canopen/co_core.c)
target_include_directories(foc_canopen PUBLIC canopen)
target_compile_options(foc_canopen PRIVATE ${FOC_WARNINGS})

add_library(foc_services STATIC
    services/fault.c
    services/config_store.c)
target_include_directories(foc_services PUBLIC services)
target_link_libraries(foc_services PUBLIC foc_common)
target_compile_options(foc_services PRIVATE ${FOC_WARNINGS})

add_library(foc_app_core STATIC
    app/cia402.c
    app/drive.c
    app/params.c
    app/co_app.c)
target_include_directories(foc_app_core PUBLIC app)
target_link_libraries(foc_app_core PUBLIC foc_control foc_canopen foc_services foc_common)
target_compile_options(foc_app_core PRIVATE ${FOC_WARNINGS})

add_library(foc_boot_logic STATIC bootloader/boot_logic.c)
target_include_directories(foc_boot_logic PUBLIC bootloader)
target_compile_options(foc_boot_logic PRIVATE ${FOC_WARNINGS})

# Coverage instrumentation for the libraries under test.
if(FOC_COVERAGE AND NOT CMAKE_CROSSCOMPILING)
    foreach(lib foc_common foc_control foc_canopen foc_services foc_app_core foc_boot_logic)
        target_compile_options(${lib} PRIVATE --coverage -O0 -g)
        target_link_options(${lib} PUBLIC --coverage)
    endforeach()
endif()

if(NOT CMAKE_CROSSCOMPILING)
    return()
endif()

# ---------------------------------------------------------------------------
# Target-only: third-party code, drivers, executables
# ---------------------------------------------------------------------------
include(FetchContent)
if(POLICY CMP0169)
    cmake_policy(SET CMP0169 OLD)   # FetchContent_Populate() without add_subdirectory
endif()
FetchContent_Declare(cmsis_core
    GIT_REPOSITORY https://github.com/STMicroelectronics/cmsis_core.git
    GIT_TAG v5.9.0_20250520
    GIT_SHALLOW TRUE)
FetchContent_Declare(cmsis_device_g4
    GIT_REPOSITORY https://github.com/STMicroelectronics/cmsis_device_g4.git
    GIT_TAG v1.2.6
    GIT_SHALLOW TRUE)
FetchContent_Declare(freertos_kernel
    GIT_REPOSITORY https://github.com/FreeRTOS/FreeRTOS-Kernel.git
    GIT_TAG V11.1.0
    GIT_SHALLOW TRUE)
FetchContent_GetProperties(cmsis_core)
if(NOT cmsis_core_POPULATED)
    FetchContent_Populate(cmsis_core)
endif()
FetchContent_GetProperties(cmsis_device_g4)
if(NOT cmsis_device_g4_POPULATED)
    FetchContent_Populate(cmsis_device_g4)
endif()
FetchContent_GetProperties(freertos_kernel)
if(NOT freertos_kernel_POPULATED)
    FetchContent_Populate(freertos_kernel)
endif()

enable_language(ASM)

# CMSIS + startup (ST templates)
add_library(stm32g4_cmsis STATIC
    ${cmsis_device_g4_SOURCE_DIR}/Source/Templates/system_stm32g4xx.c
    ${cmsis_device_g4_SOURCE_DIR}/Source/Templates/gcc/startup_stm32g474xx.s)
target_include_directories(stm32g4_cmsis PUBLIC
    ${cmsis_core_SOURCE_DIR}/Include
    ${cmsis_device_g4_SOURCE_DIR}/Include)
target_compile_definitions(stm32g4_cmsis PUBLIC STM32G474xx)

# Pure layers also need the device define (for CMSIS includes via board.h).
foreach(lib foc_common foc_control foc_canopen foc_services foc_app_core foc_boot_logic)
    target_compile_definitions(${lib} PUBLIC STM32G474xx)
endforeach()

add_library(foc_bsp STATIC
    bsp/board.c
    drivers/pwm_tim1.c
    drivers/adc_isense.c
    drivers/encoder_as5047p.c
    drivers/drv835x.c
    drivers/fdcan.c
    drivers/cordic.c
    drivers/ocp_comp.c
    drivers/flash_g4.c
    drivers/watchdog.c)
target_include_directories(foc_bsp PUBLIC bsp drivers)
target_link_libraries(foc_bsp PUBLIC stm32g4_cmsis foc_control foc_canopen foc_services)
target_compile_options(foc_bsp PRIVATE ${FOC_WARNINGS})

# FreeRTOS kernel (heap_4, Cortex-M4F port)
add_library(freertos STATIC
    ${freertos_kernel_SOURCE_DIR}/tasks.c
    ${freertos_kernel_SOURCE_DIR}/queue.c
    ${freertos_kernel_SOURCE_DIR}/list.c
    ${freertos_kernel_SOURCE_DIR}/portable/MemMang/heap_4.c
    ${freertos_kernel_SOURCE_DIR}/portable/GCC/ARM_CM4F/port.c)
target_include_directories(freertos PUBLIC
    app
    ${freertos_kernel_SOURCE_DIR}/include
    ${freertos_kernel_SOURCE_DIR}/portable/GCC/ARM_CM4F)
target_link_libraries(freertos PUBLIC stm32g4_cmsis)

find_package(Python3 COMPONENTS Interpreter REQUIRED)

# Helper: .elf -> .bin/.hex + size report
function(foc_firmware_outputs target)
    add_custom_command(TARGET ${target} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${target}> $<TARGET_FILE_DIR:${target}>/${target}.bin
        COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${target}> $<TARGET_FILE_DIR:${target}>/${target}.hex
        COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${target}>
        VERBATIM)
endfunction()

# ---- application (slot A) ----
add_executable(foc_app app/main.c)
set_target_properties(foc_app PROPERTIES SUFFIX ".elf")
target_link_libraries(foc_app PRIVATE foc_app_core foc_bsp foc_boot_logic freertos)
target_compile_options(foc_app PRIVATE ${FOC_WARNINGS})
target_compile_definitions(stm32g4_cmsis PRIVATE USER_VECT_TAB_ADDRESS VECT_TAB_OFFSET=0x00008000U)
target_link_options(foc_app PRIVATE
    -T${CMAKE_CURRENT_SOURCE_DIR}/bsp/stm32g474_app.ld
    -Wl,-Map=$<TARGET_FILE_DIR:foc_app>/foc_app.map -Wl,--print-memory-usage)
foc_firmware_outputs(foc_app)
# Patch image size + CRC32 into the header (bootloader checks it).
add_custom_command(TARGET foc_app POST_BUILD
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/sign_image.py
            $<TARGET_FILE_DIR:foc_app>/foc_app.bin
    VERBATIM)

# ---- bootloader ----
# The bootloader uses its own (non-relocated) CMSIS system file build.
add_library(stm32g4_cmsis_boot STATIC
    ${cmsis_device_g4_SOURCE_DIR}/Source/Templates/system_stm32g4xx.c
    ${cmsis_device_g4_SOURCE_DIR}/Source/Templates/gcc/startup_stm32g474xx.s)
target_include_directories(stm32g4_cmsis_boot PUBLIC
    ${cmsis_core_SOURCE_DIR}/Include
    ${cmsis_device_g4_SOURCE_DIR}/Include)
target_compile_definitions(stm32g4_cmsis_boot PUBLIC STM32G474xx)

add_executable(foc_bootloader
    bootloader/main.c
    bsp/board.c
    drivers/fdcan.c
    drivers/flash_g4.c)
set_target_properties(foc_bootloader PROPERTIES SUFFIX ".elf")
target_include_directories(foc_bootloader PRIVATE bsp drivers app)
target_link_libraries(foc_bootloader PRIVATE
    stm32g4_cmsis_boot foc_canopen foc_services foc_common foc_boot_logic foc_control)
target_compile_options(foc_bootloader PRIVATE ${FOC_WARNINGS} -Os)
target_link_options(foc_bootloader PRIVATE
    -T${CMAKE_CURRENT_SOURCE_DIR}/bsp/stm32g474_boot.ld
    -Wl,-Map=$<TARGET_FILE_DIR:foc_bootloader>/foc_bootloader.map -Wl,--print-memory-usage)
foc_firmware_outputs(foc_bootloader)
