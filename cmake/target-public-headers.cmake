function(get_target_public_headers target output_variable_name)

    get_target_property(header_dirs ${target} INTERFACE_INCLUDE_DIRECTORIES)
    get_target_property(header_system_dirs ${target} INTERFACE_SYSTEM_INCLUDE_DIRECTORIES)

    set(non_system_dirs ${header_dirs})
    foreach(sys_dir ${header_system_dirs})
        list(REMOVE_ITEM non_system_dirs "${sys_dir}")
    endforeach()

    header_directories("${non_system_dirs}" header_files)

    set(${output_variable_name} ${header_files} PARENT_SCOPE)

endfunction()


function(get_header_files include_directories output_variable_name)

    header_directories("${include_directories}" header_files)

    set(${output_variable_name} ${header_files} PARENT_SCOPE)

endfunction()

macro(header_directories header_dirs return_list)

    foreach(header_dir ${header_dirs})

        string(REGEX MATCHALL "\\$<BUILD_INTERFACE:([^ \t\n\r]+)>" tmp_output_variable "${header_dir}")
        if(CMAKE_MATCH_COUNT GREATER 0)
            set(hdir "${CMAKE_MATCH_1}")
        else()    
            string(GENEX_STRIP "${header_dir}" hdir)
        endif()

        if(hdir)

            file(GLOB_RECURSE new_list "${hdir}/*.hpp")
            set(file_list "")

            foreach(file_path ${new_list})
                set(file_list "${file_list}" ${file_path})
            endforeach()
            
            list(REMOVE_DUPLICATES file_list)
            set(${return_list} "${${return_list}}" "${file_list}")
            
        endif()

    endforeach()

endmacro()




