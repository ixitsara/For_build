# 2.4 GHz ESB split transport (vendored + fixed copy of badjeff/zmk-feature-split-esb)
add_subdirectory(modules/split_esb)

if(CONFIG_IVYMOUSE_USB_SYNC AND NOT CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
  zephyr_library_named(ivymouse_usb_sync)
  zephyr_library_sources(src/usb_sync.c)
endif()

if(CONFIG_PAW3395_LL)
  # Directory of the badjeff/zmk-paw3395-driver west project (holds the PixArt blob)
  set(PAW3395_MOD_DIR "${ZEPHYR_ZMK_PAW3395_DRIVER_MODULE_DIR}")
  if(NOT EXISTS "${PAW3395_MOD_DIR}/lib/paw3395/libpaw3395.a")
    message(FATAL_ERROR "PAW3395 blob not found. Keep 'zmk-paw3395-driver' in config/west.yml.")
  endif()

  zephyr_library_named(paw3395_ll)
  zephyr_library_sources(src/paw3395_ll.c)
  zephyr_library_include_directories(${PAW3395_MOD_DIR}/lib)

  add_library(paw3395_ll_blob STATIC IMPORTED GLOBAL)
  set_target_properties(paw3395_ll_blob PROPERTIES
    IMPORTED_LOCATION ${PAW3395_MOD_DIR}/lib/paw3395/libpaw3395.a)
  zephyr_library_link_libraries(paw3395_ll_blob)
endif()

if(CONFIG_IVYMOUSE_BATT_NOTIFY OR CONFIG_IVYMOUSE_BATT_LED)
  zephyr_library_named(ivymouse_battery)
  zephyr_library_sources_ifdef(CONFIG_IVYMOUSE_BATT_NOTIFY src/battery_notify.c)
  zephyr_library_sources_ifdef(CONFIG_IVYMOUSE_BATT_LED src/dongle_battery_led.c)
endif()

if(CONFIG_IVYMOUSE_KSCAN_SPDT)
  zephyr_library_named(ivymouse_kscan_spdt)
  zephyr_library_sources(src/kscan_spdt.c)
endif()

if(CONFIG_IVYMOUSE_XY_PACK)
  zephyr_library_named(ivymouse_xy_pack)
  zephyr_library_sources(src/input_processor_xy_pack.c)
endif()

if(CONFIG_IVYMOUSE_CLICK_GUARD)
  zephyr_library_named(ivymouse_click_guard)
  zephyr_library_sources(src/click_guard.c)
endif()

if(CONFIG_IVYMOUSE_ALIVE_LED)
  zephyr_library_named(ivymouse_alive_led)
  zephyr_library_sources(src/alive_led.c)
endif()

if(CONFIG_IVYMOUSE_FLASH_COMBO)
  zephyr_library_named(ivymouse_flash_combo)
  zephyr_library_sources(src/flash_combo.c)
endif()

if(CONFIG_IVYMOUSE_DPI_CONFIG)
  zephyr_library_named(ivymouse_dpi)
  zephyr_library_sources(src/mouse_dpi.c)
endif()

if(CONFIG_IVYMOUSE_CONFIG_IFACE)
  zephyr_library_named(ivymouse_config)
  zephyr_library_sources(src/dongle_config.c)
endif()
