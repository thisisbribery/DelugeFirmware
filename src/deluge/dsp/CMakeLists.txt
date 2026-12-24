
file (GLOB_RECURSE deluge_dsp_SOURCES
  CONFIGURE_DEPENDS
  ${CMAKE_CURRENT_LIST_DIR}/*.c
  ${CMAKE_CURRENT_LIST_DIR}/*.cpp
  ${CMAKE_CURRENT_LIST_DIR}/*.s
)

add_library(deluge_dsp STATIC ${deluge_dsp_SOURCES})

# Built on their own, so the unity batches of the other files stay as they were (two DX7 files can't share one)
set_source_files_properties(
  ${CMAKE_CURRENT_LIST_DIR}/drum_synth/gin.cpp
  ${CMAKE_CURRENT_LIST_DIR}/drum_synth/gin_kits.cpp
  ${CMAKE_CURRENT_LIST_DIR}/drum_synth/ultrakik.cpp
  ${CMAKE_CURRENT_LIST_DIR}/drum_synth/ultrakik_presets.cpp
  ${CMAKE_CURRENT_LIST_DIR}/drum_synth/tribe.cpp
  ${CMAKE_CURRENT_LIST_DIR}/drum_synth/tribe_kits.cpp
  ${CMAKE_CURRENT_LIST_DIR}/drum_synth/rings.cpp
  ${CMAKE_CURRENT_LIST_DIR}/drum_synth/brophet.cpp
  ${CMAKE_CURRENT_LIST_DIR}/drum_synth/bruno106.cpp
  ${CMAKE_CURRENT_LIST_DIR}/drum_synth/bruno106_dco.cpp
  ${CMAKE_CURRENT_LIST_DIR}/drum_synth/bruno106_chorus_fast.cpp
  ${CMAKE_CURRENT_LIST_DIR}/filter/bruno106_fast.cpp
  ${CMAKE_CURRENT_LIST_DIR}/drum_synth/brash101.cpp
  ${CMAKE_CURRENT_LIST_DIR}/drum_synth/brash101_vco.cpp
  ${CMAKE_CURRENT_LIST_DIR}/drum_synth/bruno106_hpf.cpp
  ${CMAKE_CURRENT_LIST_DIR}/drum_synth/bruno106_chorus.cpp
  ${CMAKE_CURRENT_LIST_DIR}/filter/bruno106.cpp
  ${CMAKE_CURRENT_LIST_DIR}/drum_synth/broog.cpp
  ${CMAKE_CURRENT_LIST_DIR}/filter/broog.cpp
  ${CMAKE_CURRENT_LIST_DIR}/filter/chip_filter.cpp
  ${CMAKE_CURRENT_LIST_DIR}/oscillators/bribersaw.cpp
  ${CMAKE_CURRENT_LIST_DIR}/oscillators/chip.cpp
  PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON
)

# The massive reverb's block loops are written for NEON: let the vectoriser version them (cheap model, not very-cheap)
set_source_files_properties(
  ${CMAKE_CURRENT_LIST_DIR}/reverb/massive_core.cpp
  PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON
  COMPILE_OPTIONS "-fvect-cost-model=cheap;-ftree-vectorize"
)

target_include_directories(deluge_dsp PRIVATE
  ${CMAKE_CURRENT_LIST_DIR}/..
  ${SHARED_INCLUDE}
)

target_include_directories(deluge_dsp PUBLIC
  ${CMAKE_CURRENT_BINARY_DIR}
)

set_target_properties(deluge_dsp
    PROPERTIES
        C_STANDARD ${DELUGE_C_STANDARD}
        C_STANDARD_REQUIRED ON
        CXX_STANDARD ${DELUGE_CXX_STANDARD}
        CXX_STANDARD_REQUIRED ON
        CXX_EXTENSIONS ON
        UNITY_BUILD true
)

target_link_libraries(deluge_dsp PRIVATE
    NE10
    eyalroz_printf
    argon
)

target_compile_definitions(deluge_dsp PUBLIC
        $<$<CONFIG:DEBUG,RELWITHDEBINFO>:IN_HARDWARE_DEBUG=1>
        $<$<CONFIG:DEBUG,RELWITHDEBINFO>:ENABLE_TEXT_OUTPUT=1>
)

target_compile_options(deluge_dsp PRIVATE
    ${DELUGE_COMMON_COMPILE_OPTIONS}
    # use a unity build instead (combine all cpp to one before compiling), which has similar gains without the arm/thumb issues
    "-fno-lto"
    # we're not using lto so go ahead and inline
    "-finline-functions"
    # Build dsp code with arm mode
    "-marm"
)
