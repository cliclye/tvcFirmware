cmake_minimum_required(VERSION 3.22)

project(EasyTVCFirmware LANGUAGES C)

# Firmware identity sent over the ground link (SYS/HELLO): short git hash, "+" if uncommitted edits.
execute_process(COMMAND git rev-parse --short=8 HEAD WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
                OUTPUT_VARIABLE EASYTVC_GIT_HASH OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
execute_process(COMMAND git status --porcelain --untracked-files=no WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
                OUTPUT_VARIABLE EASYTVC_GIT_DIRTY OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
if(NOT EASYTVC_GIT_HASH)
    set(EASYTVC_GIT_HASH "unknown")
elseif(EASYTVC_GIT_DIRTY)
    set(EASYTVC_GIT_HASH "${EASYTVC_GIT_HASH}+")
endif()

set(EASYTVC_CORE_SOURCES
    Core/Src/app.c
    Core/Src/attitude.c
    Core/Src/bme280.c
    Core/Src/bmi088.c
    Core/Src/bus.c
    Core/Src/easytvc_safety.c
    Core/Src/flight_check.c
    Core/Src/flight_fsm.c
    Core/Src/logger.c
    Core/Src/nav.c
    Core/Src/pid.c
    Core/Src/pyro_seq.c
    Core/Src/telemetry.c
    Core/Src/settings.c
    Core/Src/controller.c
    Core/Src/protocol.c
    Core/Src/runtime.c
    Core/Src/pad_arm.c
    Core/Src/servo_test.c
    Core/Src/run_mode.c
    Core/Src/recovery_charge.c
    Core/Src/tunables.c
    Core/Src/pyro_test.c
    Core/Src/text_line.c
    Core/Src/link.c
)

# STM32F405 register-level drivers. These touch memory-mapped peripherals and inline
# Cortex-M asm, so they are built for the MCU only and never for the host tests.
set(EASYTVC_HW_SOURCES
    Core/Src/stm32f4xx.c
    Core/Src/spi_driver.c
    Core/Src/i2c_driver.c
    Core/Src/pwm_driver.c
    Core/Src/uart_driver.c
    Core/Src/hardware_bus.c
    Core/Src/sd_raw.c
    Core/Src/data_logger.c
    Core/Src/adc_driver.c
)

if(CMAKE_SYSTEM_PROCESSOR STREQUAL "arm")
    # Compile the entire flight core for the real CPU as well as host tests.
    # This archive is NOT an operational board image: hardware adapters are still required.
    add_library(easytvc_core STATIC ${EASYTVC_CORE_SOURCES})
    target_include_directories(easytvc_core PUBLIC Core/Inc)
    target_compile_features(easytvc_core PUBLIC c_std_11)
    target_compile_options(easytvc_core PRIVATE -mcpu=cortex-m4 -mthumb -mfloat-abi=hard
        -mfpu=fpv4-sp-d16 -ffreestanding -ffunction-sections -fdata-sections -Wall -Wextra -Werror)
    add_library(easytvc_hw STATIC ${EASYTVC_HW_SOURCES})
    target_include_directories(easytvc_hw PUBLIC Core/Inc)
    target_compile_features(easytvc_hw PUBLIC c_std_11)
    target_compile_options(easytvc_hw PRIVATE -mcpu=cortex-m4 -mthumb -mfloat-abi=hard
        -mfpu=fpv4-sp-d16 -ffreestanding -ffunction-sections -fdata-sections -Wall -Wextra -Werror)
    target_link_libraries(easytvc_hw PUBLIC easytvc_core)

    set(EASYTVC_LINKER_SCRIPT ${CMAKE_CURRENT_SOURCE_DIR}/ld/stm32f405rg.ld)

    # Two images from the same source: the bench image never arms and lets the gimbal follow the
    # board by hand; the flight image arms on the pad and runs TVC during boost.
    # gpio_init.c and easytvc_safety.c hold the pyro lock, so they are compiled per image:
    # the lock (EASYTVC_PYRO_OUTPUTS_COMPILED_IN) comes from Core/Inc/easytvc_safety.h, the one
    # master switch, unless an image forces it (the pyro bench image: always 1).
    function(easytvc_image name bench_mode main_source)
        add_executable(${name}
            ${main_source}
            Core/Src/startup_stm32f405rg.c
            Core/Src/easytvc_safety.c
            Core/Src/gpio_init.c
        )
        target_include_directories(${name} PRIVATE Core/Inc)
        target_compile_features(${name} PRIVATE c_std_11)
        target_compile_definitions(${name} PRIVATE EASYTVC_BENCH_MODE=${bench_mode}
            EASYTVC_GIT_HASH="${EASYTVC_GIT_HASH}")
        if(ARGC GREATER 3)
            target_compile_definitions(${name} PRIVATE EASYTVC_PYRO_OUTPUTS_COMPILED_IN=${ARGV3})
        endif()
        target_compile_options(${name} PRIVATE
            -mcpu=cortex-m4
            -mthumb
            -mfloat-abi=hard
            -mfpu=fpv4-sp-d16
            -ffreestanding
            -fdata-sections
            -ffunction-sections
            -fno-common
            -Wall
            -Wextra
            -Werror
        )
        target_link_libraries(${name} PRIVATE easytvc_hw easytvc_core m)
        target_link_options(${name} PRIVATE
            -mcpu=cortex-m4
            -mthumb
            -mfloat-abi=hard
            -mfpu=fpv4-sp-d16
            -nostartfiles
            --specs=nano.specs
            --specs=nosys.specs
            -Wl,--gc-sections
            -Wl,-T,${EASYTVC_LINKER_SCRIPT}
            -Wl,-Map,${CMAKE_CURRENT_BINARY_DIR}/${name}.map
        )
        add_custom_command(TARGET ${name} POST_BUILD
            COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${name}> ${CMAKE_CURRENT_BINARY_DIR}/${name}.hex
            COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${name}> ${CMAKE_CURRENT_BINARY_DIR}/${name}.bin
            COMMENT "Writing ${name}.hex and ${name}.bin"
        )
    endfunction()

    easytvc_image(easytvc_bench 1 Core/Src/main.c)
    easytvc_image(easytvc_flight 0 Core/Src/main.c)
    # Sensor test: reads every sensor, logs every raw reading to SD, never arms or moves a servo.
    easytvc_image(easytvc_sensortest 1 Core/Src/sensor_test.c)
    # Servo centre: holds every servo at its centre pulse and does nothing else (fitting horns).
    easytvc_image(easytvc_center 1 Core/Src/servo_center.c)
    # Servo test: loops X sweeps, Y sweeps, circles and diagonals until power is removed. Silent.
    easytvc_image(easytvc_servotest 1 Core/Src/servo_demo.c)
    # Pyro bench test: the bench image (never arms, never flies) with the pyro outputs unlocked, so
    # Studio's pyro ground test really switches P1/P3. Only ever with a test load on the terminals.
    easytvc_image(easytvc_pyrobench 1 Core/Src/main.c 1)
else()
    add_library(easytvc_core STATIC ${EASYTVC_CORE_SOURCES})
    target_include_directories(easytvc_core PUBLIC Core/Inc)
    target_compile_features(easytvc_core PUBLIC c_std_11)
    target_compile_options(easytvc_core PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(easytvc_core PUBLIC m)
    set_target_properties(easytvc_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

    # link.c is compiled in directly so Studio's tests can check its own decoder against the C encoder.
    add_library(easytvc_studio SHARED Core/Src/studio_sim.c Core/Src/flight_sim3d.c Core/Src/link.c)
    target_link_libraries(easytvc_studio PRIVATE easytvc_core)
    target_compile_options(easytvc_studio PRIVATE -Wall -Wextra -Werror)

    add_executable(easytvc_test_core tests/test_core.c)
    target_link_libraries(easytvc_test_core PRIVATE easytvc_core)
    target_compile_options(easytvc_test_core PRIVATE -UNDEBUG)

    add_executable(easytvc_test_preflight tests/test_preflight.c)
    target_link_libraries(easytvc_test_preflight PRIVATE easytvc_core)
    target_compile_options(easytvc_test_preflight PRIVATE -Wall -Wextra -Werror -UNDEBUG)

    # The whole board program flown on a simulated F15 rocket with the pyro outputs compiled in.
    add_executable(easytvc_test_board_flight tests/test_board_flight.c)
    target_link_libraries(easytvc_test_board_flight PRIVATE easytvc_core)
    target_compile_options(easytvc_test_board_flight PRIVATE -Wall -Wextra -Werror -UNDEBUG)

    add_executable(easytvc_test_reliability tests/test_reliability.c)
    target_link_libraries(easytvc_test_reliability PRIVATE easytvc_core)
    target_compile_options(easytvc_test_reliability PRIVATE -Wall -Wextra -Werror -UNDEBUG)

    add_executable(easytvc_test_drivers tests/test_drivers.c)
    target_link_libraries(easytvc_test_drivers PRIVATE easytvc_core)
    target_compile_options(easytvc_test_drivers PRIVATE -Wall -Wextra -Werror -UNDEBUG)

    # The SD logger is hardware-independent apart from sd_raw, which the test replaces.
    add_executable(easytvc_test_logger tests/test_logger.c Core/Src/data_logger.c)
    target_include_directories(easytvc_test_logger PRIVATE Core/Inc)
    target_compile_options(easytvc_test_logger PRIVATE -Wall -Wextra -Werror -UNDEBUG)

    # The real sd_raw.c with a simulated card and clock: SD trouble must never stall the control loop.
    add_executable(easytvc_test_sd_raw tests/test_sd_raw.c Core/Src/sd_raw.c Core/Src/data_logger.c)
    target_include_directories(easytvc_test_sd_raw PRIVATE Core/Inc)
    target_compile_options(easytvc_test_sd_raw PRIVATE -Wall -Wextra -Werror -UNDEBUG)

    add_executable(easytvc_test_flight tests/test_flight.c)
    target_link_libraries(easytvc_test_flight PRIVATE easytvc_core)
    target_compile_options(easytvc_test_flight PRIVATE -Wall -Wextra -Werror -UNDEBUG)

    add_executable(easytvc_test_sim3d tests/test_sim3d.c Core/Src/flight_sim3d.c)
    target_link_libraries(easytvc_test_sim3d PRIVATE easytvc_core)
    target_compile_options(easytvc_test_sim3d PRIVATE -Wall -Wextra -Werror -UNDEBUG)

    add_executable(easytvc_test_link tests/test_link.c)
    target_link_libraries(easytvc_test_link PRIVATE easytvc_core)
    target_compile_options(easytvc_test_link PRIVATE -Wall -Wextra -Werror -UNDEBUG)

    add_executable(easytvc_sim tests/sim_flight.c)
    target_link_libraries(easytvc_sim PRIVATE easytvc_core)

    add_executable(easytvc_protocol_fixture tests/protocol_console.c)
    target_link_libraries(easytvc_protocol_fixture PRIVATE easytvc_core)

    enable_testing()
    add_test(NAME easytvc_test_core COMMAND easytvc_test_core)
    foreach(scenario valid sd_absent corrupt incompatible bad_range reset sd_full no_baro)
        add_test(NAME preflight_${scenario} COMMAND easytvc_test_preflight ${scenario})
        set_tests_properties(preflight_${scenario} PROPERTIES TIMEOUT 5)
    endforeach()
    add_test(NAME easytvc_test_board_flight COMMAND easytvc_test_board_flight)
    add_test(NAME easytvc_test_reliability COMMAND easytvc_test_reliability)
    add_test(NAME easytvc_test_drivers COMMAND easytvc_test_drivers)
    add_test(NAME easytvc_test_logger COMMAND easytvc_test_logger)
    add_test(NAME easytvc_test_sd_raw COMMAND easytvc_test_sd_raw)
    add_test(NAME easytvc_test_flight COMMAND easytvc_test_flight)
    add_test(NAME easytvc_test_sim3d COMMAND easytvc_test_sim3d)
    add_test(NAME easytvc_test_link COMMAND easytvc_test_link)
endif()
