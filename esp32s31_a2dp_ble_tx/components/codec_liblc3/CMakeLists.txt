set(LC3_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../../lib/codec/liblc3")

idf_component_register(
    SRCS
        "${LC3_ROOT}/src/attdet.c"
        "${LC3_ROOT}/src/bits.c"
        "${LC3_ROOT}/src/bwdet.c"
        "${LC3_ROOT}/src/energy.c"
        "${LC3_ROOT}/src/lc3.c"
        "${LC3_ROOT}/src/ltpf.c"
        "${LC3_ROOT}/src/mdct.c"
        "${LC3_ROOT}/src/plc.c"
        "${LC3_ROOT}/src/sns.c"
        "${LC3_ROOT}/src/spec.c"
        "${LC3_ROOT}/src/tables.c"
        "${LC3_ROOT}/src/tns.c"
    INCLUDE_DIRS
        "${LC3_ROOT}/include"
)

target_compile_options(${COMPONENT_LIB} PRIVATE
    -O3
    -Wno-unused-parameter
    -Wno-sign-compare
    -Wno-maybe-uninitialized
    -Wno-unused-variable
    -Wno-unused-function
)
