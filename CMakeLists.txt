set(srcs
    "src/uac2_host.c"
    "src/uac2_parse.c"
    "src/uac2_ctrl.c"
    "src/uac2_stream.c"
    "src/uac2_pacing.c"
    "src/uac2_desc.c"
    "src/uac2_req.c"
    "src/uac2_report.c"
    )

# The UAC 1.0 parser is a separate module so that it can be dropped from the
# image with CONFIG_UAC2_DISABLE_UAC1.
if(NOT CONFIG_UAC2_DISABLE_UAC1)
    list(APPEND srcs "src/uac2_desc_v1.c")
endif()

idf_component_register(SRCS ${srcs}
                       INCLUDE_DIRS "include"
                       PRIV_INCLUDE_DIRS "src"
                       REQUIRES usb
                       PRIV_REQUIRES esp_ringbuf esp_hw_support esp_timer
                       )

# The USB Host library owns the peripheral; the driver only uses its client API.
idf_build_get_property(target IDF_TARGET)
if(${target} STREQUAL "linux")
    # Host based unit tests compile the pure logic module separately.
    return()
endif()
