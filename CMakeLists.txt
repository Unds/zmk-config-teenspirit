if(CONFIG_TEENSPIRIT_TYPING_COUNTER)
  target_sources(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src/typing_counter.c)
  # The counter only watches: both functions are passed straight through to ZMK's own.
  zephyr_ld_options(-Wl,--wrap=raise_zmk_position_state_changed
                    -Wl,--wrap=zmk_behavior_invoke_binding)
endif()
