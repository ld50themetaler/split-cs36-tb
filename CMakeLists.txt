if(CONFIG_SHIELD_SPLIT_CS36_TB_LEFT OR CONFIG_SHIELD_SPLIT_CS36_TB_RIGHT)
  target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_sources(app PRIVATE
    src/input_processor_trackball_accel.c
    src/studio_ble_prospector_bridge.c
  )
  if(CONFIG_PAW3222)
    target_sources(app PRIVATE src/paw3222.c)
  endif()
endif()
