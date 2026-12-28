set(FDK_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../../lib/codec/fdk-aac/cpp")

file(GLOB FDK_AACDEC_SRCS    "${FDK_ROOT}/libAACdec/src/*.cpp")
file(GLOB FDK_MPEGTDEC_SRCS  "${FDK_ROOT}/libMpegTPDec/src/*.cpp")
file(GLOB FDK_SBRDEC_SRCS    "${FDK_ROOT}/libSBRdec/src/*.cpp")
file(GLOB FDK_SACDEC_SRCS    "${FDK_ROOT}/libSACdec/src/*.cpp")
file(GLOB FDK_ARITH_SRCS     "${FDK_ROOT}/libArithCoding/src/*.cpp")
file(GLOB FDK_DRCDEC_SRCS    "${FDK_ROOT}/libDRCdec/src/*.cpp")
file(GLOB FDK_FDK_SRCS       "${FDK_ROOT}/libFDK/src/*.cpp")
file(GLOB FDK_PCMUTILS_SRCS  "${FDK_ROOT}/libPCMutils/src/*.cpp")
file(GLOB FDK_SYS_SRCS       "${FDK_ROOT}/libSYS/src/*.cpp")

idf_component_register(
    SRCS
        ${FDK_AACDEC_SRCS}
        ${FDK_MPEGTDEC_SRCS}
        ${FDK_SBRDEC_SRCS}
        ${FDK_SACDEC_SRCS}
        ${FDK_ARITH_SRCS}
        ${FDK_DRCDEC_SRCS}
        ${FDK_FDK_SRCS}
        ${FDK_PCMUTILS_SRCS}
        ${FDK_SYS_SRCS}
    INCLUDE_DIRS
        "${FDK_ROOT}/libAACdec/include"
        "${FDK_ROOT}/libSYS/include"
        "${FDK_ROOT}/libMpegTPDec/include"
        "${FDK_ROOT}/libFDK/include"
        "${FDK_ROOT}/libPCMutils/include"
        "${FDK_ROOT}/libSBRdec/include"
        "${FDK_ROOT}/libSACdec/include"
        "${FDK_ROOT}/libArithCoding/include"
        "${FDK_ROOT}/libDRCdec/include"
)

target_compile_options(${COMPONENT_LIB} PRIVATE
    -O2
    -ffunction-sections
    -fdata-sections
    -Wno-narrowing
    -Wno-unused-variable
    -Wno-unused-but-set-variable
    -Wno-unused-function
    -Wno-sign-compare
    -Wno-shift-negative-value
    -Wno-array-bounds
    -Wno-stringop-overflow
    -Wno-deprecated-declarations
    -Wno-class-memaccess
    -Wno-misleading-indentation
    -Wno-maybe-uninitialized
    -Wno-strict-aliasing
    -Wno-parentheses
    -Wno-empty-body
)
