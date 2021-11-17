
add_library(openthread-platform-settings)

target_compile_options(openthread-platform-settings PRIVATE ${OT_CFLAGS})

target_sources(openthread-platform-settings PRIVATE settings_ram.c)

target_link_libraries(openthread-platform-settings PRIVATE ot-config)