cmake_minimum_required(VERSION 3.28.1)

set(CMAKE_TOOLCHAIN_FILE ${CMAKE_SOURCE_DIR}/cmake/stm32_toolchain.cmake)

project(Dragonfly C ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -T${CMAKE_SOURCE_DIR}/linker/stm32f401.ld")
set(FIREFLY_DIR ${CMAKE_SOURCE_DIR}/firefly)

add_subdirectory(firefly)

set(CUBEMX_DIR ${CMAKE_SOURCE_DIR}/vendor/cubemx)

file(GLOB CUBEMX_DRIVER_SOURCES CONFIGURE_DEPENDS
    ${CUBEMX_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal*.c
    ${CUBEMX_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_ll_*.c
)

add_library(cubemx OBJECT
    ${CUBEMX_DRIVER_SOURCES}
    ${CUBEMX_DIR}/Core/Src/main.c
    ${CUBEMX_DIR}/Core/Src/gpio.c
    ${CUBEMX_DIR}/Core/Src/dma.c
    ${CUBEMX_DIR}/Core/Src/i2c.c
    ${CUBEMX_DIR}/Core/Src/tim.c
    ${CUBEMX_DIR}/Core/Src/usart.c
    ${CUBEMX_DIR}/Core/Src/stm32f4xx_it.c
    ${CUBEMX_DIR}/Core/Src/stm32f4xx_hal_msp.c
    ${CUBEMX_DIR}/Core/Src/stm32f4xx_hal_timebase_tim.c
    ${CUBEMX_DIR}/Core/Src/system_stm32f4xx.c
)

set_source_files_properties(${CUBEMX_DIR}/Core/Src/main.c PROPERTIES
    COMPILE_DEFINITIONS main=cubemx_main
)

set_source_files_properties(${CUBEMX_DIR}/Core/Src/stm32f4xx_it.c PROPERTIES
    COMPILE_DEFINITIONS "NMI_Handler=cubemx_NMI_Handler;HardFault_Handler=cubemx_HardFault_Handler;MemManage_Handler=cubemx_MemManage_Handler;BusFault_Handler=cubemx_BusFault_Handler;UsageFault_Handler=cubemx_UsageFault_Handler;SVC_Handler=cubemx_SVC_Handler;DebugMon_Handler=cubemx_DebugMon_Handler;PendSV_Handler=cubemx_PendSV_Handler;SysTick_Handler=cubemx_SysTick_Handler"
)

target_compile_definitions(cubemx PUBLIC
    USE_FULL_LL_DRIVER
    USE_HAL_DRIVER
    STM32F401xC
)

target_include_directories(cubemx SYSTEM PUBLIC
    ${CUBEMX_DIR}/Drivers/STM32F4xx_HAL_Driver/Inc
    ${CUBEMX_DIR}/Drivers/CMSIS/Device/ST/STM32F4xx/Include
    ${CUBEMX_DIR}/Drivers/CMSIS/Include
    ${CUBEMX_DIR}/Core/Inc
    ${CUBEMX_DIR}
)

target_include_directories(cubemx PRIVATE
    ${CUBEMX_DIR}/Core/Inc
)

file(GLOB_RECURSE DRAGONFLY_SOURCES CONFIGURE_DEPENDS ${CMAKE_SOURCE_DIR}/src/*.c)

add_executable(dragonfly 
    ${DRAGONFLY_SOURCES}
    Dragonfly_Protocol/crc.c
    Dragonfly_Protocol/protocol_codec.c
    startup/stm32f401.c
)

file(GLOB_RECURSE DRAGONFLY_HEADERS CONFIGURE_DEPENDS ${CMAKE_SOURCE_DIR}/src/*.h)

set(DRAGONFLY_INCLUDES "")
foreach(header ${DRAGONFLY_HEADERS})
    get_filename_component(header_dir ${header} DIRECTORY)
    list(APPEND DRAGONFLY_INCLUDES ${header_dir})
endforeach()
list(REMOVE_DUPLICATES DRAGONFLY_INCLUDES)

target_include_directories(dragonfly PRIVATE
    ${DRAGONFLY_INCLUDES}

    # Submodules
    firefly
    Dragonfly_Protocol
)

target_link_libraries(dragonfly
    cubemx
    hal_stm32f401
    kernel
    port_cortex_m4
    m
)

find_program(OPENOCD openocd)

if (OPENOCD) 
    add_custom_target(flash COMMAND ${OPENOCD} -f interface/stlink.cfg -f target/stm32f4x.cfg -c "program $<TARGET_FILE:dragonfly> verify reset exit" DEPENDS dragonfly USES_TERMINAL)
endif()
