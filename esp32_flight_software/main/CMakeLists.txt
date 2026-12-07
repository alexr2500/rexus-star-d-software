idf_component_register(
    SRCS "main.c"
         "mode_manager.c"
         "state_machine.c"
         "mode_executor.c"
         "error_manager.c"
         "health_monitor.c"
         "telemetry.c"
         "temperature_control.c"
         "sensors.c"
         "watchdog.c"
         "focus.c"
         "ground_console.c"
         "syringe.c"
         "calibration.c"
         "sensor_frame.c"
    INCLUDE_DIRS "."
    REQUIRES drivers links protocol esp_timer nvs_flash esp_driver_usb_serial_jtag
)
