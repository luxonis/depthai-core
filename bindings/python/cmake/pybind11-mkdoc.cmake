include(target-public-headers)

function(target_pybind11_mkdoc_setup_combined output_file_base enforce targets)

    set(all_filtered_header_files)
    set(include_directories)
    set(compile_definitions)

    foreach(target ${targets})
        get_target_property(original_target ${target} ALIASED_TARGET)
        if(original_target)
            set(target ${original_target})
        endif()

        if(NOT TARGET ${target})
            message(FATAL_ERROR "Target ${target} does not exist.")
        endif()

        get_target_public_headers(${target} header_files)
        foreach(header ${header_files})
            if(NOT header MATCHES "^/usr/include")
                list(APPEND all_filtered_header_files ${header})
            endif()
        endforeach()

        list(APPEND include_directories "$<TARGET_PROPERTY:${target},INCLUDE_DIRECTORIES>")
        list(APPEND compile_definitions "$<TARGET_PROPERTY:${target},INTERFACE_COMPILE_DEFINITIONS>")
    endforeach()
    set(include_directories "$<REMOVE_DUPLICATES:${include_directories}>")
    set(compile_definitions "$<REMOVE_DUPLICATES:${compile_definitions}>")

    set(output_file "${output_file_base}")

    pybind11_mkdoc_setup_internal_combined("${output_file}" "${all_filtered_header_files}" "${include_directories}" "${compile_definitions}" ${enforce})
endfunction()

function(pybind11_mkdoc_setup_internal_combined output_path mkdoc_headers include_dirs compile_defs enforce)

    set(PYBIND11_MKDOC_MODULE_NAME "pybind11_mkdoc")
    set(PYBIND11_MKDOC_TARGET_NAME "pybind11_mkdoc")

    message(STATUS "Checking for pybind11_mkdoc")
    execute_process(COMMAND ${PYTHON_EXECUTABLE} -m ${PYBIND11_MKDOC_MODULE_NAME} --help RESULT_VARIABLE error OUTPUT_QUIET ERROR_QUIET)
    if(error)
        set(message "Checking for pybind11_mkdoc - not found, docstrings not available")
        if(NOT enforce)
            message(STATUS ${message})
        else()
            message(FATAL_ERROR ${message})
        endif()
        return()
    else()
        message(STATUS "Checking for pybind11_mkdoc - found, docstrings available")
    endif()

    set(mkdoc_sysroot_arg "")
    set(mkdoc_env "")
    if(APPLE)
        set(mkdoc_sysroot "${CMAKE_OSX_SYSROOT}")
        if(NOT IS_DIRECTORY "${mkdoc_sysroot}")
            execute_process(COMMAND xcrun --show-sdk-path OUTPUT_VARIABLE mkdoc_sysroot OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
        endif()
        if(IS_DIRECTORY "${mkdoc_sysroot}")
            # One argument: pybind11_mkdoc takes each argument that does not start with '-' as a header
            set(mkdoc_sysroot_arg "-isysroot${mkdoc_sysroot}")
        endif()
        execute_process(COMMAND xcrun --find clang OUTPUT_VARIABLE mkdoc_clang OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
        get_filename_component(mkdoc_clang_bin_dir "${mkdoc_clang}" DIRECTORY)
        get_filename_component(mkdoc_libclang_dir "${mkdoc_clang_bin_dir}/../lib" ABSOLUTE)
        if(NOT DEFINED ENV{LIBCLANG_LIBRARY_PATH} AND mkdoc_clang AND EXISTS "${mkdoc_libclang_dir}/libclang.dylib")
            set(mkdoc_env "LIBCLANG_LIBRARY_PATH=${mkdoc_libclang_dir}")
        endif()
    endif()

    get_filename_component(output_directory "${output_path}" DIRECTORY)
    # The docstrings depend on the mkdoc arguments too. file(GENERATE) changes this file only when the
    # arguments change, so a reconfigure does not run mkdoc again or recompile the bindings.
    set(mkdoc_args_file "${output_directory}/pybind11_mkdoc_args_$<CONFIG>.txt")
    set(mkdoc_warning_args "-Wno-unknown-warning-option;-Wno-missing-template-arg-list-after-template-kw")
    set(mkdoc_include_args "$<$<BOOL:${include_dirs}>:-I$<JOIN:${include_dirs},;-I>>")
    set(mkdoc_define_args "$<$<BOOL:${compile_defs}>:-D$<JOIN:${compile_defs},;-D>>")
    file(GENERATE OUTPUT "${mkdoc_args_file}" CONTENT "${mkdoc_warning_args}\n${mkdoc_include_args}\n${mkdoc_define_args}\n${mkdoc_env}\n${mkdoc_sysroot_arg}\n${mkdoc_headers}\n")
    add_custom_command(
        OUTPUT "${output_path}"
        COMMAND ${CMAKE_COMMAND} -E make_directory "${output_directory}"
        COMMAND
            ${CMAKE_COMMAND} -E env ${mkdoc_env}
            ${PYTHON_EXECUTABLE}
            -m ${PYBIND11_MKDOC_MODULE_NAME}
            -w 80
            -o "${output_path}"
            -std=c++17
            ${mkdoc_warning_args}
            ${mkdoc_sysroot_arg}
            "${mkdoc_include_args}"
            "${mkdoc_define_args}"
            ${mkdoc_headers}
        DEPENDS ${mkdoc_headers} "${mkdoc_args_file}"
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        COMMENT "Creating docstrings with ${PYTHON_EXECUTABLE} -m ${PYBIND11_MKDOC_MODULE_NAME} ..."
        VERBATIM
        COMMAND_EXPAND_LISTS
    )

    add_custom_target(
        ${PYBIND11_MKDOC_TARGET_NAME}
        DEPENDS "${output_path}"
    )


endfunction()
