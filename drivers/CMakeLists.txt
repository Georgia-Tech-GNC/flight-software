# When adding new source files to core, make sure to add those files to this list
set(DRIVER_SOURCES
    servo/servo.c
    rgb-led/rgb_led.c
    lps25hbtr/lps25hbtr.c
    cpt9091a/cpt9091a.c
    mfc/mfc.c
    lsm6dsv/lsm6dsv.c
    user_time/user_time.c
    w25q/w25q.c
    w25q/w25q_lfs.c
    w25q/usb_msc.c
    adis16500/adis16500.c
)

# When adding new include's directories to core, make sure to add those files to this list 
set(DRIVER_INCLUDES
    servo
    rgb-led
    lps25hbtr
    cpt9091a
    mfc
    lsm6dsv
    user_time
    w25q
    adis16500
)

target_sources(${CMAKE_PROJECT_NAME} PUBLIC ${DRIVER_SOURCES})
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ${DRIVER_INCLUDES})

# Add all items in $CORE_SOURCES to the list of warning-enabled files
list(TRANSFORM DRIVER_SOURCES PREPEND "${CMAKE_SOURCE_DIR}/drivers/")
list(APPEND STRICT_WARNINGS_WHITELIST ${DRIVER_SOURCES})
set(STRICT_WARNINGS_WHITELIST "${STRICT_WARNINGS_WHITELIST}" PARENT_SCOPE)
