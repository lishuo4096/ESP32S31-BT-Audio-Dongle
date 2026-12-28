set(LHDCV5_DEC_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../../lib/codec/LHDC-V5-Decoder")

idf_component_register(
    SRCS
        "${LHDCV5_DEC_ROOT}/decoder/lhdc_bit_reader.c"
        "${LHDCV5_DEC_ROOT}/decoder/lhdc_dec.c"
        "${LHDCV5_DEC_ROOT}/decoder/lhdc_diag_config.c"
        "${LHDCV5_DEC_ROOT}/decoder/lhdc_entropy_dec.c"
        "${LHDCV5_DEC_ROOT}/decoder/lhdc_imdct.c"
        "${LHDCV5_DEC_ROOT}/decoder/lhdc_sns_synth.c"
        "${LHDCV5_DEC_ROOT}/decoder/lhdc_tables.c"
    INCLUDE_DIRS
        "${LHDCV5_DEC_ROOT}/decoder"
    PRIV_REQUIRES
        log
        esp_common
        esp_timer
        heap
        freertos
)

target_compile_options(${COMPONENT_LIB} PRIVATE
    -O3
    -Wno-unused-parameter
    -Wno-sign-compare
    -Wno-maybe-uninitialized
    -Wno-unused-variable
    -Wno-unused-function
)
