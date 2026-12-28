configure_file(util/firmware_version.h.in util/firmware_version.h @ONLY)
add_subdirectory(dsp)
add_subdirectory(gui/l10n)
add_subdirectory(gui/menu_item/generate)
add_subdirectory(version)

# Add the sources to the target
file(GLOB_RECURSE deluge_SOURCES CONFIGURE_DEPENDS
  ${CMAKE_CURRENT_LIST_DIR}/*.S
  ${CMAKE_CURRENT_LIST_DIR}/*.c
  ${CMAKE_CURRENT_LIST_DIR}/*.cpp
)

add_dependencies(deluge deluge_strings deluge_version)

# Filter out DSP sources as those are built as part of the deluge_dsp library
list(FILTER deluge_SOURCES EXCLUDE REGEX .*/dsp/.*)

# Ensure the menu sources are built prior to building the main target
add_dependencies(deluge deluge_menus)

# Screens, menus and browsers are built for size: they never run while audio renders, and the boot loader can't start an
# image past a certain size (checked at the end of the linker script). The UI timer runs on every pass of the main loop, so it isn't.
file(GLOB_RECURSE deluge_gui_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_LIST_DIR}/gui/*.cpp)
list(FILTER deluge_gui_SOURCES EXCLUDE REGEX .*/ui_timer_manager.cpp)
# What Glass is sent, too: big, and no sound in it
list(APPEND deluge_gui_SOURCES ${CMAKE_CURRENT_LIST_DIR}/hid/hid_sysex.cpp)
set_source_files_properties(${deluge_gui_SOURCES} TARGET_DIRECTORY deluge PROPERTIES COMPILE_OPTIONS "-Os")
# Linked last: of a function in a header (the reverbs, AutoParam...) the linker keeps the first copy it meets, and that has
# to be one built for speed.
list(REMOVE_ITEM deluge_SOURCES ${deluge_gui_SOURCES})

target_sources(deluge PUBLIC
  ${deluge_SOURCES}
  # Add strings-sources explicitly: since they're build artefacts clean nukes them,
  # and if they're not there in the first place then the source glob won't find them,
  # and they only get generated not built.
  ${deluge_strings_SOURCES}
  ${deluge_gui_SOURCES}
)

target_include_directories(deluge PUBLIC
    ${deluge_version_INCLUDES}
    ${CMAKE_CURRENT_BINARY_DIR}
    ${CMAKE_CURRENT_LIST_DIR}
    ${SHARED_INCLUDE}
)

target_link_libraries(deluge PUBLIC
    fatfs
    NE10
    RZA1
    eyalroz_printf
    deluge_dsp
)

target_compile_definitions(deluge PUBLIC
    $<$<CONFIG:DEBUG,RELWITHDEBINFO>:IN_HARDWARE_DEBUG=1>
    $<$<CONFIG:DEBUG,RELWITHDEBINFO>:ENABLE_TEXT_OUTPUT=1>
)

if(ENABLE_RTT)
    message(STATUS "RTT enabled for deluge")
    target_compile_definitions(deluge PUBLIC
        $<$<CONFIG:DEBUG,RELWITHDEBINFO>:HAVE_RTT=1>
    )
    target_link_libraries(deluge PUBLIC
        $<$<CONFIG:DEBUG,RELWITHDEBINFO>:RTT>
    )
endif(ENABLE_RTT)

if(ENABLE_SYSEX_LOAD)
    message(STATUS "Sysex firmware loading enabled for deluge")
    target_compile_definitions(deluge PUBLIC ENABLE_SYSEX_LOAD=1)
endif(ENABLE_SYSEX_LOAD)

if(ENABLE_MATRIX_DEBUG)
    message(STATUS "Extra pad matrix debug enabled for deluge")
    target_compile_definitions(deluge PUBLIC ENABLE_MATRIX_DEBUG=1)
endif(ENABLE_MATRIX_DEBUG)

