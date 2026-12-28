set(LHDCV5_ENC_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../../lib/codec/LHDC-V5-Encoder")

idf_component_register(
    SRCS
        "${LHDCV5_ENC_ROOT}/src/lhdcv5_math.c"
        "${LHDCV5_ENC_ROOT}/src/lhdcv5_arith.c"
        "${LHDCV5_ENC_ROOT}/src/lhdcv5_bitout.c"
        "${LHDCV5_ENC_ROOT}/src/lhdcv5_fft.c"
        "${LHDCV5_ENC_ROOT}/src/lhdcv5_level.c"
        "${LHDCV5_ENC_ROOT}/src/lhdcv5_header.c"
        "${LHDCV5_ENC_ROOT}/src/lhdcv5_freq.c"
        "${LHDCV5_ENC_ROOT}/src/lhdcv5_tables.c"
        "${LHDCV5_ENC_ROOT}/src/lhdcv5_workspace.c"
        "${LHDCV5_ENC_ROOT}/src/lhdcv5_process.c"
        "${LHDCV5_ENC_ROOT}/src/lhdcv5_cirbuf.c"
        "${LHDCV5_ENC_ROOT}/src/lhdcv5_api.c"
    INCLUDE_DIRS
        "${LHDCV5_ENC_ROOT}/include"
    PRIV_INCLUDE_DIRS
        "${LHDCV5_ENC_ROOT}/src"
)

target_compile_definitions(${COMPONENT_LIB} PRIVATE
    LHDCV5_MAX_SAMPLE_RATE=96000
)

target_compile_options(${COMPONENT_LIB} PRIVATE
    -O3
    -Wno-unused-parameter
    -Wno-sign-compare
    -Wno-maybe-uninitialized
    -Wno-unused-variable
    -Wno-unused-function
)
