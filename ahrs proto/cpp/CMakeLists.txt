# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico CACHE STRING "Board type")

cmake_minimum_required(VERSION 3.13)

# Find the Pico SDK (uses PICO_SDK_PATH). Must come before project().
include(pico_sdk_import.cmake)

project(ahrs_horizon C CXX ASM)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_executable(ahrs_horizon
    main.cpp      # config, sensor fusion, main loop
    st7789.cpp    # display driver
    i2c_bus.cpp   # hardware + bit-banged I2C
    mpu.cpp       # MPU6050 / MPU9250 driver
    horizon.cpp   # framebuffer drawing + the horizon itself
)

target_link_libraries(ahrs_horizon pico_stdlib hardware_i2c hardware_spi)

# printf goes over USB, not the UART pins
pico_enable_stdio_usb(ahrs_horizon 1)
pico_enable_stdio_uart(ahrs_horizon 0)

# Produce the .uf2 you drag onto the Pico
pico_add_extra_outputs(ahrs_horizon)
