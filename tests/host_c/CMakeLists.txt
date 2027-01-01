cmake_minimum_required(VERSION 3.16)
project(mcu_bsp_toolkit_host_tests LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
enable_testing()

get_filename_component(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)

function(add_host_suite target_name)
    cmake_parse_arguments(ARG "" "" "SOURCES;INCLUDES;DEFINES" ${ARGN})
    add_executable(${target_name} ${ARG_SOURCES})
    target_include_directories(${target_name} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" ${ARG_INCLUDES})
    if(ARG_DEFINES)
        target_compile_definitions(${target_name} PRIVATE ${ARG_DEFINES})
    endif()
    if(MSVC)
        target_compile_options(${target_name} PRIVATE /W3)
    else()
        target_compile_options(${target_name} PRIVATE -Wall -Wextra)
        target_link_libraries(${target_name} PRIVATE m)
    endif()
    add_test(NAME ${target_name} COMMAND ${target_name})
endfunction()

# STM32 pure-C suites
add_host_suite(test_stm32_alg
    SOURCES
        test_alg_suite.c
        "${REPO_ROOT}/stm32/ALG/alg_pid.c"
        "${REPO_ROOT}/stm32/ALG/alg_kalman.c"
        "${REPO_ROOT}/stm32/ALG/alg_competition.c"
    INCLUDES "${REPO_ROOT}/stm32/ALG"
)

add_host_suite(test_stm32_actuators
    SOURCES
        test_bsp_actuators.c
        "${REPO_ROOT}/stm32/舵机/bsp_servo.c"
        "${REPO_ROOT}/stm32/步进电机/bsp_stepper.c"
        "${REPO_ROOT}/stm32/霍尔电机/bsp_encoder_motor.c"
    INCLUDES
        "${REPO_ROOT}/stm32/舵机"
        "${REPO_ROOT}/stm32/步进电机"
        "${REPO_ROOT}/stm32/霍尔电机"
)

add_host_suite(test_stm32_spi_w25qxx
    SOURCES
        test_bsp_spi_w25qxx.c
        "${REPO_ROOT}/stm32/SPI总线/bsp_spi.c"
        "${REPO_ROOT}/stm32/W25QXX/bsp_w25qxx.c"
    INCLUDES
        "${REPO_ROOT}/stm32/SPI总线"
        "${REPO_ROOT}/stm32/W25QXX"
)

add_host_suite(test_stm32_i2c_mpu6050
    SOURCES
        test_bsp_i2c_mpu6050.c
        "${REPO_ROOT}/stm32/总线sw_i2c/bsp_sw_i2c.c"
        "${REPO_ROOT}/stm32/mpu6050/bsp_mpu6050.c"
    INCLUDES
        "${REPO_ROOT}/stm32/总线sw_i2c"
        "${REPO_ROOT}/stm32/mpu6050"
)

# TI MSPM0G3507 pure-C suites
add_host_suite(test_mspm0_alg
    SOURCES
        test_alg_suite.c
        "${REPO_ROOT}/mspm0g3507/ALG/alg_pid.c"
        "${REPO_ROOT}/mspm0g3507/ALG/alg_kalman.c"
        "${REPO_ROOT}/mspm0g3507/ALG/alg_competition.c"
    INCLUDES "${REPO_ROOT}/mspm0g3507/ALG"
)

add_host_suite(test_mspm0_key_led_uart
    SOURCES
        test_bsp_key_led_uart.c
        "${REPO_ROOT}/mspm0g3507/按键/bsp_key.c"
        "${REPO_ROOT}/mspm0g3507/LED/bsp_led.c"
        "${REPO_ROOT}/mspm0g3507/串口/bsp_uart.c"
    INCLUDES
        "${REPO_ROOT}/mspm0g3507/按键"
        "${REPO_ROOT}/mspm0g3507/LED"
        "${REPO_ROOT}/mspm0g3507/串口"
)

add_host_suite(test_mspm0_actuators
    SOURCES
        test_bsp_actuators.c
        "${REPO_ROOT}/mspm0g3507/舵机/bsp_servo.c"
        "${REPO_ROOT}/mspm0g3507/步进电机/bsp_stepper.c"
        "${REPO_ROOT}/mspm0g3507/霍尔电机/bsp_encoder_motor.c"
    INCLUDES
        "${REPO_ROOT}/mspm0g3507/舵机"
        "${REPO_ROOT}/mspm0g3507/步进电机"
        "${REPO_ROOT}/mspm0g3507/霍尔电机"
    DEFINES TARGET_MSPM0
)

add_host_suite(test_mspm0_spi_w25qxx
    SOURCES
        test_bsp_spi_w25qxx.c
        "${REPO_ROOT}/mspm0g3507/SPI总线/bsp_spi.c"
        "${REPO_ROOT}/mspm0g3507/W25QXX/bsp_w25qxx.c"
    INCLUDES
        "${REPO_ROOT}/mspm0g3507/SPI总线"
        "${REPO_ROOT}/mspm0g3507/W25QXX"
)

add_host_suite(test_mspm0_i2c_mpu6050
    SOURCES
        test_bsp_i2c_mpu6050.c
        "${REPO_ROOT}/mspm0g3507/总线sw_i2c/bsp_sw_i2c.c"
        "${REPO_ROOT}/mspm0g3507/mpu6050/bsp_mpu6050.c"
    INCLUDES
        "${REPO_ROOT}/mspm0g3507/总线sw_i2c"
        "${REPO_ROOT}/mspm0g3507/mpu6050"
)
