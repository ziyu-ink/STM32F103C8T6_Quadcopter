cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME Remote_Control)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
#
# 下面的分组 = 搭建顺序：从下往上，每加一组都能单独验收一次。
# 编译顺序本身对链接没有影响，这里保留它作为一条约定。
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here

    # ── 阶段 1：基础设施（串口能打印、DWT 能读毫秒）
    HAL_Port/DEBUG/Src/debug.c
    HAL_Port/DWT/Src/dwt.c

    # ── 阶段 2：输入与指示（按键能读、灯能亮、蜂鸣器能响）
    HAL_Port/LED/Src/led.c
    HAL_Port/KEY/Src/key.c
    HAL_Port/BEEP/Src/beep.c

    # ── 阶段 3：总线与引脚（SPI1/SPI2 能通、片选/DC/RST 可控）
    HAL_Port/SPI_PORT/Src/spi_port.c
    HAL_Port/NRF24L01_GPIO/Src/nrf24l01_gpio.c
    HAL_Port/OLED_GPIO/Src/oled_gpio.c

    # ── 阶段 4：采样与存储（6 路 ADC 能读、参数掉电能记住）
    HAL_Port/ADC_PORT/Src/adc_port.c
    HAL_Port/EEPROM_EMU/Src/eeprom_emu.c

    # ── 阶段 5：USB HID（电脑能枚举、能收发 64 字节报告）
    HAL_Port/USB_HID_PORT/Src/usb_hid_port.c

    # ── 阶段 6：设备驱动（NRF 能收发、OLED 能亮、按键能消抖、HID 能打包）
    Driver/NRF24L01/Src/nrf24l01.c
    Driver/OLED/Src/oled_font.c
    Driver/OLED/Src/oled.c
    Driver/KEY_EVENT/Src/key_event.c
    Driver/USB_HID/Src/usb_hid.c

    # ── 阶段 7：参数与协议（参数掉电能读回、ANO 帧能组能解）
    Middleware/PARAM/Src/param.c
    Middleware/ANO_PROTOCOL/Src/ano_protocol.c

    # ── 阶段 8：链路与摇杆（能对频、能发 10 通道）
    Middleware/NRF_LINK/Src/nrf_link.c
    Middleware/STICK/Src/stick.c

    # ── 阶段 9：应用与界面（四档节拍跑起来、6 页 OLED 能切）
    Middleware/APP/Src/app.c
    Middleware/UI/Src/ui.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths

    HAL_Port/DEBUG/Inc
    HAL_Port/DWT/Inc
    HAL_Port/LED/Inc
    HAL_Port/KEY/Inc
    HAL_Port/BEEP/Inc
    HAL_Port/SPI_PORT/Inc
    HAL_Port/NRF24L01_GPIO/Inc
    HAL_Port/OLED_GPIO/Inc
    HAL_Port/ADC_PORT/Inc
    HAL_Port/EEPROM_EMU/Inc
    HAL_Port/USB_HID_PORT/Inc
    Driver/NRF24L01/Inc
    Driver/OLED/Inc
    Driver/KEY_EVENT/Inc
    Driver/USB_HID/Inc
    Middleware/PARAM/Inc
    Middleware/ANO_PROTOCOL/Inc
    Middleware/NRF_LINK/Inc
    Middleware/STICK/Inc
    Middleware/UI/Inc
    Middleware/APP/Inc
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# 保持 -g3 可调试，但用 -Os 压体积（后出现的优化等级覆盖前面的 -O0）
target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE -Os -g0)
