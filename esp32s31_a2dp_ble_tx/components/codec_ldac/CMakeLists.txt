set(LDAC_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../../lib/codec/libldac")

idf_component_register(
    SRCS
        "${LDAC_ROOT}/src/ldaclib.c"
        "${LDAC_ROOT}/src/ldacBT.c"
        "${LDAC_ROOT}/abr/src/ldacBT_abr.c"
    INCLUDE_DIRS
        "${LDAC_ROOT}/inc"
        "${LDAC_ROOT}/abr/inc"
    PRIV_INCLUDE_DIRS
        "${LDAC_ROOT}/src"
)

target_compile_options(${COMPONENT_LIB} PRIVATE
    -O3
    -fsigned-char
    -Wno-unused-parameter
    -Wno-sign-compare
    -Wno-misleading-indentation
    -Wno-maybe-uninitialized
    -Wno-implicit-fallthrough
    -Wno-unused-variable
    -Wno-unused-function
    -Wno-unused-but-set-variable
    -Wno-strict-aliasing
)
