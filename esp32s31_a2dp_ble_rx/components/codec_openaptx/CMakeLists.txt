set(OPENAPTX_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../../lib/codec/libopenaptx")

idf_component_register(
    SRCS
        "${OPENAPTX_ROOT}/openaptx.c"
    INCLUDE_DIRS
        "${OPENAPTX_ROOT}"
)

target_compile_options(${COMPONENT_LIB} PRIVATE
    -O3
    -Wno-unused-parameter
    -Wno-sign-compare
    -Wno-maybe-uninitialized
    -Wno-unused-variable
    -Wno-unused-function
)
