set(FDK_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../../lib/codec/fdk-aac/cpp")

file(GLOB FDK_AACENC_SRCS   "${FDK_ROOT}/libAACenc/src/*.cpp")
file(GLOB FDK_MPEGTPE_SRCS  "${FDK_ROOT}/libMpegTPEnc/src/*.cpp")
file(GLOB FDK_SBRENC_SRCS   "${FDK_ROOT}/libSBRenc/src/*.cpp")
file(GLOB FDK_SACENC_SRCS   "${FDK_ROOT}/libSACenc/src/*.cpp")
file(GLOB FDK_FDK_SRCS      "${FDK_ROOT}/libFDK/src/*.cpp")
file(GLOB FDK_PCMUTILS_SRCS "${FDK_ROOT}/libPCMutils/src/*.cpp")
file(GLOB FDK_SYS_SRCS      "${FDK_ROOT}/libSYS/src/*.cpp")

idf_component_register(
    SRCS
        ${FDK_AACENC_SRCS}
        ${FDK_MPEGTPE_SRCS}
        ${FDK_SBRENC_SRCS}
        ${FDK_SACENC_SRCS}
        ${FDK_FDK_SRCS}
        ${FDK_PCMUTILS_SRCS}
        ${FDK_SYS_SRCS}
    INCLUDE_DIRS
        "${FDK_ROOT}/libAACenc/include"
        "${FDK_ROOT}/libSYS/include"
        "${FDK_ROOT}/libMpegTPEnc/include"
        "${FDK_ROOT}/libFDK/include"
        "${FDK_ROOT}/libPCMutils/include"
        "${FDK_ROOT}/libSBRenc/include"
        "${FDK_ROOT}/libSACenc/include"
)

target_compile_options(${COMPONENT_LIB} PRIVATE
    -O3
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
)
