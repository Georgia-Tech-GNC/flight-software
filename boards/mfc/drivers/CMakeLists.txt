# When adding new source files to core, make sure to add those files to this list
set(DRIVER_SOURCES
    servo/servo.c
    rgb-led/rgb_led.c
    lps25hbtr/lps25hbtr.c
    cpt9091a/cpt9091a.c
    mfc/mfc.c
)

# When adding new include's directories to core, make sure to add those files to this list 
set(DRIVER_INCLUDES
    servo/
    rgb-led/
    lps25hbtr
    cpt9091a
    mfc
)

target_sources(mfc PUBLIC ${DRIVER_SOURCES})
target_include_directories(mfc PRIVATE ${DRIVER_INCLUDES})

# Build our own code with strict warnings
set_property(SOURCE ${DRIVER_SOURCES} TARGET_DIRECTORY mfc APPEND PROPERTY COMPILE_OPTIONS ${WARNING_FLAGS})
