idf_component_register(SRCS "steteskop_main.c" "dsp.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_driver_i2s esp_driver_uart esp_driver_usb_serial_jtag esp_timer)
# DSP çekirdeği her zaman -O2 ile derlensin (debug yapılandırmada bile)
set_source_files_properties(dsp.c PROPERTIES COMPILE_OPTIONS "-O2")
