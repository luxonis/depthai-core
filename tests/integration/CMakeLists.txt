cmake_minimum_required(VERSION 3.20)

if(NOT TEST_FIND_PACKAGE)
    add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../../" depthai-core EXCLUDE_FROM_ALL)
endif()

set(TARGET_NAME myapp)
project(integration-test)

if(TEST_FIND_PACKAGE)
    find_package(depthai CONFIG REQUIRED)
endif()

function(add_runtime_dependencies depending_target dependency)
    if(WIN32)
        if(TARGET ${dependency})
            get_property(imported_configs TARGET ${dependency} PROPERTY IMPORTED_CONFIGURATIONS)
            set(dlls "")
            foreach(cfg ${imported_configs})
                get_property(dll TARGET ${dependency} PROPERTY IMPORTED_LOCATION_${cfg})
                set(dlls ${depthai_dll_libraries} $<$<CONFIG:${cfg}>:${dll}>)
            endforeach()
        endif()
        if(CMAKE_VERSION VERSION_LESS "3.21")
            file(GLOB depthai_dll_libraries "${HUNTER_INSTALL_PREFIX}/bin/*.dll")
        else()
            set(depthai_dll_libraries "$<TARGET_RUNTIME_DLLS:${depending_target}>")
        endif()
        add_custom_command(TARGET ${depending_target} POST_BUILD COMMAND
            ${CMAKE_COMMAND} -E copy_if_different ${dlls} ${depthai_dll_libraries} $<TARGET_FILE_DIR:${depending_target}>
            COMMAND_EXPAND_LISTS
        )
    endif()
endfunction()

include(CTest)
enable_testing()

add_executable(integration-test-core src/main.cpp)
target_link_libraries(integration-test-core PRIVATE depthai::core)
add_runtime_dependencies(integration-test-core usb-1.0)
add_test(integration-test-core integration-test-core)

if(TARGET depthai::opencv)
    add_executable(integration-test-opencv src/main.cpp)
    target_link_libraries(integration-test-opencv PRIVATE depthai::opencv)
    add_runtime_dependencies(integration-test-opencv usb-1.0)
    add_test(integration-test-opencv integration-test-opencv)
endif()
