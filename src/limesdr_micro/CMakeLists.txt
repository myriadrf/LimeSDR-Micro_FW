target_compile_definitions(limesdr-micro-m4 PUBLIC "-DLMS7002M_CLOCK")
target_sources(limesdr-micro-m4 PRIVATE
    limesdr_micro.c
    mclk1.c
    limesdr_commands.c
    eeprom.c
    leds.c
    rx_agc.c
    timer64.c
)

target_link_libraries(limesdr-micro-m4 PRIVATE lms7002m)
