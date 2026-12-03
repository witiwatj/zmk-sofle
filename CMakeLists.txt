# Keyboard status over raw HID (src/status_hid.c), built only on the left
# half, where the raw_hid_adapter shield turns on CONFIG_RAW_HID.
if(CONFIG_ZMK_STATUS_HID)
  zephyr_library()
  zephyr_library_sources(src/status_hid.c)
  zephyr_library_include_directories(${APPLICATION_SOURCE_DIR}/include)
endif()
