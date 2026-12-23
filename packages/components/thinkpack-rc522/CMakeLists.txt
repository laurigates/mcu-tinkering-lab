# A project that has this component on its path but no reader selects no board
# (Kconfig), and gets no driver: there are no pins to build it for.
set(srcs "")
if(NOT CONFIG_THINKPACK_RC522_BOARD_UNSET)
    set(srcs "rc522_driver.c")
endif()

idf_component_register(SRCS ${srcs}
                    INCLUDE_DIRS "include"
                    REQUIRES driver esp_timer log)
