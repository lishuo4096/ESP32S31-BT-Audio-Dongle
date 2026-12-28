set(LDACDEC_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../../lib/codec/libldacdec")

idf_component_register(
    SRCS
        "libldacdec.c"
        "bit_allocation.c"
        "${LDACDEC_ROOT}/huffCodes.c"
        "bit_reader.c"
        "utility.c"
        "imdct.c"
        "spectrum.c"
    INCLUDE_DIRS
        "."
        "${LDACDEC_ROOT}"
)

target_compile_options(${COMPONENT_LIB} PRIVATE
    -O3
    -fsingle-precision-constant
    -ffunction-sections
    -fdata-sections
    -Wno-return-type
    -Wno-unused-variable
    -Wno-unused-function
    -Wno-sign-compare
    -Wno-missing-field-initializers
)
