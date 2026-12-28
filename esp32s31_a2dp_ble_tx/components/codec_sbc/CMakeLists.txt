set(SBC_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../../lib/codec/libsbc")

idf_component_register(
    SRCS
        "${SBC_ROOT}/src/sbc.c"
        "${SBC_ROOT}/src/bits.c"
    INCLUDE_DIRS
        "${SBC_ROOT}/include"
)

target_compile_options(${COMPONENT_LIB} PRIVATE
    -O2
    -Wno-unused-parameter
    -Wno-sign-compare
    -Wno-maybe-uninitialized
    -Wno-unused-variable
    -Wno-unused-function
)
