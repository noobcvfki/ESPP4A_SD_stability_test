idf_component_register(SRCS "main.c" INCLUDE_DIRS "." REQUIRES driver fatfs sdmmc esp_timer console soc)
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=sd_host_slot_start_command")
