# WiFi components are always listed (IDF resolves REQUIRES before it reads CONFIG_ values), but
# udp_link.cpp only references them when CONFIG_PERABOT_TELEM_WIFI is set, so the linker drops
# all radio code from the competition build. Verified with nm on build/perabot.elf.
idf_component_register(
  SRCS
    "clock.cpp"
    "nvs.cpp"
    "uart.cpp"
    "i2c.cpp"
    "adc.cpp"
    "pcnt.cpp"
    "pwm.cpp"
    "capture.cpp"
    "rmt.cpp"
    "udp_link.cpp"
  INCLUDE_DIRS
    "include"
  REQUIRES
    config
    core
    esp_timer
    nvs_flash
    esp_driver_uart
    esp_driver_i2c
    esp_adc
    esp_driver_pcnt
    esp_driver_ledc
    esp_driver_mcpwm
    esp_driver_gpio
    esp_driver_rmt
  PRIV_REQUIRES
    esp_wifi
    esp_netif
    esp_event
    lwip
)
