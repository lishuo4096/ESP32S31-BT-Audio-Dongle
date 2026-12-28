idf_component_register(
    SRCS
        "bt_a2dp_ldac_ext.c"
    INCLUDE_DIRS
        "include"
    REQUIRES
        bt
)

idf_component_get_property(bt_lib bt COMPONENT_LIB)

# Expose bt_ldac_ext headers and Bluedroid internal headers cleanly
target_include_directories(${COMPONENT_LIB} PRIVATE
    "${IDF_PATH}/components/bt/common/include"
    "${IDF_PATH}/components/bt/common/osi/include"
    "${IDF_PATH}/components/bt/common/btc/include"
    "${IDF_PATH}/components/bt/host/bluedroid/common/include"
    "${IDF_PATH}/components/bt/host/bluedroid/bta/include"
    "${IDF_PATH}/components/bt/host/bluedroid/btc/include"
    "${IDF_PATH}/components/bt/host/bluedroid/btc/profile/std/include"
    "${IDF_PATH}/components/bt/host/bluedroid/btc/profile/std/a2dp/include"
    "${IDF_PATH}/components/bt/host/bluedroid/stack/include"
    "${IDF_PATH}/components/bt/host/bluedroid/api/include/api"
)

# Replace the 3 Bluedroid A2DP source files inside the bt component with our project-local LDAC patches
get_target_property(_bt_srcs ${bt_lib} SOURCES)
if(_bt_srcs)
    set(_new_srcs "")
    set(_replaced_cnt 0)
    foreach(_src IN LISTS _bt_srcs)
        if(_src MATCHES "host/bluedroid/bta/av/bta_av_aact\\.c$")
            list(APPEND _new_srcs "${CMAKE_CURRENT_LIST_DIR}/bluedroid_patch/bta_av_aact.c")
            math(EXPR _replaced_cnt "${_replaced_cnt} + 1")
            message(STATUS "bt_ldac_ext: replaced ${_src}")
        elseif(_src MATCHES "host/bluedroid/btc/profile/std/a2dp/bta_av_co\\.c$")
            list(APPEND _new_srcs "${CMAKE_CURRENT_LIST_DIR}/bluedroid_patch/bta_av_co.c")
            math(EXPR _replaced_cnt "${_replaced_cnt} + 1")
            message(STATUS "bt_ldac_ext: replaced ${_src}")
        elseif(_src MATCHES "host/bluedroid/btc/profile/std/a2dp/btc_av\\.c$")
            list(APPEND _new_srcs "${CMAKE_CURRENT_LIST_DIR}/bluedroid_patch/btc_av.c")
            math(EXPR _replaced_cnt "${_replaced_cnt} + 1")
            message(STATUS "bt_ldac_rx_ext: replaced ${_src}")
        elseif(_src MATCHES "host/bluedroid/btc/profile/std/a2dp/btc_a2dp_sink_ext_coedc\\.c$")
            list(APPEND _new_srcs "${CMAKE_CURRENT_LIST_DIR}/bluedroid_patch/btc_a2dp_sink_ext_coedc.c")
            math(EXPR _replaced_cnt "${_replaced_cnt} + 1")
            message(STATUS "bt_ldac_rx_ext: replaced ${_src}")
        elseif(_src MATCHES "host/bluedroid/stack/avdt/avdt_scb_act\\.c$")
            list(APPEND _new_srcs "${CMAKE_CURRENT_LIST_DIR}/bluedroid_patch/avdt_scb_act.c")
            math(EXPR _replaced_cnt "${_replaced_cnt} + 1")
            message(STATUS "bt_ldac_rx_ext: replaced ${_src}")
        elseif(_src MATCHES "host/bluedroid/stack/btm/btm_ble\\.c$")
            list(APPEND _new_srcs "${CMAKE_CURRENT_LIST_DIR}/bluedroid_patch/btm_ble.c")
            math(EXPR _replaced_cnt "${_replaced_cnt} + 1")
            message(STATUS "bt_ldac_rx_ext: replaced ${_src} (CTKD RPA/device_type fix)")
        elseif(_src MATCHES "host/bluedroid/stack/smp/smp_utils\\.c$")
            list(APPEND _new_srcs "${CMAKE_CURRENT_LIST_DIR}/bluedroid_patch/smp_utils.c")
            math(EXPR _replaced_cnt "${_replaced_cnt} + 1")
            message(STATUS "bt_ldac_rx_ext: replaced ${_src} (CTKD NVS auth_mode fix)")
        else()
            list(APPEND _new_srcs "${_src}")
        endif()
    endforeach()

    if(NOT _replaced_cnt EQUAL 7)
        message(FATAL_ERROR "bt_ldac_rx_ext: expected to replace 7 Bluedroid files, got ${_replaced_cnt}")
    endif()

    set_target_properties(${bt_lib} PROPERTIES SOURCES "${_new_srcs}")
    target_compile_definitions(${bt_lib} PRIVATE
        A2D_MEDIA_CT_NON_A2DP=0xFF
        AVDT_CODEC_SIZE=20
        AVDT_NUM_SEPS=7
        BTA_AV_MAX_SEPS=7
        AVDT_NUM_TC_TBL=10
    )
    # Upstream ESP-IDF esp_ble_audio/host/adapter/bluedroid/profiles/vcs.c triggers
    # -Werror=array-bounds when VOCS_INST_COUNT=0 / AICS_INST_COUNT=0 under -Os.
    target_compile_options(${bt_lib} PRIVATE -Wno-array-bounds)
    target_compile_definitions(${COMPONENT_LIB} PUBLIC
        AVDT_CODEC_SIZE=20
        BT_A2DP_MAX_LOCAL_SEPS=7
    )
    target_include_directories(${bt_lib} BEFORE PRIVATE
        "${CMAKE_CURRENT_LIST_DIR}/bluedroid_patch/include"
    )
    target_include_directories(${bt_lib} PRIVATE
        "${CMAKE_CURRENT_LIST_DIR}/include"
        "${IDF_PATH}/components/bt/host/bluedroid/bta/av"
        "${IDF_PATH}/components/bt/host/bluedroid/bta/av/include"
        "${IDF_PATH}/components/bt/host/bluedroid/btc/profile/std/a2dp"
        "${IDF_PATH}/components/bt/host/bluedroid/stack/avdt/include"
        "${IDF_PATH}/components/bt/host/bluedroid/stack/btm"
        "${IDF_PATH}/components/bt/host/bluedroid/stack/btm/include"
        "${IDF_PATH}/components/bt/host/bluedroid/stack/smp"
        "${IDF_PATH}/components/bt/host/bluedroid/stack/smp/include"
    )
else()
    message(FATAL_ERROR "bt_ldac_ext: failed to query bt component SOURCES")
endif()
