# CleanBot: firmware en C para Raspberry Pi Pico W
cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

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
set(PICO_BOARD pico_w CACHE STRING "Board type")

include(pico_sdk_import.cmake)

project(CleanBot C CXX ASM)

pico_sdk_init()

set(OPCIONES_COMPILACION -Wall -Wextra -O2)

# Pagina del celular (web/pagina.html) como arreglo en flash; se regenera al cambiar el .html
set(PAGINA_FUENTE ${CMAKE_CURRENT_LIST_DIR}/web/pagina.html)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${PAGINA_FUENTE})
file(READ ${PAGINA_FUENTE} PAGINA_HEX HEX)
string(REGEX REPLACE "([0-9a-f][0-9a-f])" "0x\\1," PAGINA_HEX "${PAGINA_HEX}")
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/generado/pagina_html.h
     "/* Generado por CMake desde web/pagina.html: no editar. */\n#include <stdint.h>\nstatic const uint8_t PAGINA_HTML[] = { ${PAGINA_HEX} };\n")

# Libreria comun del CleanBot (se amplía incrementalmente por subsistema)
add_library(cleanbot_lib STATIC
    src/systick.c
    src/imu.c
    src/traccion.c
    src/navegacion.c
    src/wifi.c
    src/borde.c
    src/distancia.c
    src/obstaculo.c
    src/tof.c
    src/evasion.c
    src/microinterruptores.c
    src/succion.c
    src/buzzer.c
)
target_include_directories(cleanbot_lib PUBLIC ${CMAKE_CURRENT_LIST_DIR}/include)
target_include_directories(cleanbot_lib PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/generado)
target_link_libraries(cleanbot_lib PUBLIC
    pico_stdlib
    pico_cyw43_arch_lwip_poll
    pico_lwip_mdns
    hardware_i2c
    hardware_gpio
    hardware_irq
    hardware_watchdog
    hardware_pwm
)
target_compile_options(cleanbot_lib PRIVATE ${OPCIONES_COMPILACION})

function(crear_programa nombre)
    add_executable(${nombre} ${ARGN})
    target_link_libraries(${nombre} cleanbot_lib)
    target_compile_options(${nombre} PRIVATE ${OPCIONES_COMPILACION})
    pico_set_program_name(${nombre} "${nombre}")
    pico_set_program_version(${nombre} "0.2")
    pico_enable_stdio_uart(${nombre} 0)
    pico_enable_stdio_usb(${nombre} 1)
    pico_add_extra_outputs(${nombre})
endfunction()

crear_programa(prueba_imu      test/prueba_imu.c)
crear_programa(prueba_traccion test/prueba_traccion.c)
crear_programa(prueba_wifi     test/prueba_wifi.c)
crear_programa(prueba_recta    test/prueba_recta.c)
crear_programa(prueba_borde    test/prueba_borde.c)
crear_programa(prueba_tof      test/prueba_tof.c)
crear_programa(prueba_tof_cable test/prueba_tof_cable.c)
crear_programa(prueba_parachoques test/prueba_parachoques.c)
crear_programa(prueba_gp18     test/prueba_gp18.c)
crear_programa(prueba_succion  test/prueba_succion.c)
crear_programa(prueba_sensores test/prueba_sensores.c)
crear_programa(prueba_metro    test/prueba_metro.c)
target_link_libraries(prueba_metro hardware_flash)
crear_programa(prueba_empuje   test/prueba_empuje.c)
target_link_libraries(prueba_empuje hardware_flash)
crear_programa(prueba_giro     test/prueba_giro.c)
crear_programa(prueba_diagnostico test/prueba_diagnostico.c)
target_link_libraries(prueba_diagnostico hardware_flash)
# Diagnostico del chip CYW43 sin la libreria del robot (usa pico_cyw43_arch_none, no lwIP)
add_executable(prueba_cyw43 test/prueba_cyw43.c)
target_link_libraries(prueba_cyw43 pico_stdlib pico_cyw43_arch_none)
target_compile_options(prueba_cyw43 PRIVATE ${OPCIONES_COMPILACION})
pico_enable_stdio_usb(prueba_cyw43 1)
pico_add_extra_outputs(prueba_cyw43)
crear_programa(cleanbot        apps/main.c)

# printf por USB no debe bloquear el bucle (el watchdog lo reiniciaria).
target_compile_definitions(cleanbot PRIVATE PICO_STDIO_USB_STDOUT_TIMEOUT_US=1000)
