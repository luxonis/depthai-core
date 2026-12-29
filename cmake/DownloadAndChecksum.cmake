include_guard(GLOBAL)

# Download files with SHA-256 verification and atomic staging
function(DownloadAndChecksum url url_checksum output status_var)
    set(_sha256_file "${output}.sha256")
    set(_download_file "${output}.download")
    set(_checksum_download_file "${output}.checksum.download")

    if(EXISTS "${output}" AND EXISTS "${_sha256_file}")
        file(READ "${_sha256_file}" _cached_checksum)
        string(STRIP "${_cached_checksum}" _cached_checksum)
        string(REGEX MATCH "^[0-9a-fA-F]+" _cached_checksum "${_cached_checksum}")
        string(TOLOWER "${_cached_checksum}" _cached_checksum)
        string(LENGTH "${_cached_checksum}" _cached_checksum_len)
        if(_cached_checksum_len EQUAL 64)
            file(SHA256 "${output}" _existing_checksum)
            if(_existing_checksum STREQUAL _cached_checksum)
                get_filename_component(_filename "${output}" NAME)
                message(STATUS "File already downloaded (resources): ${_filename}")
                set("${status_var}" "0" PARENT_SCOPE)
                return()
            endif()
        endif()
        message(STATUS "Cached file failed checksum verification, re-downloading: ${output}")
        file(REMOVE "${output}" "${_sha256_file}")
    endif()

    get_filename_component(_output_dir "${output}" DIRECTORY)
    if(_output_dir)
        file(MAKE_DIRECTORY "${_output_dir}")
    endif()

    if(DEFINED DOWNLOADER_RETRY_NUM AND DOWNLOADER_RETRY_NUM GREATER 0)
        set(_num_retries_left "${DOWNLOADER_RETRY_NUM}")
    else()
        set(_num_retries_left 5)
    endif()
    if(DEFINED DOWNLOADER_TIMEOUT_S AND DOWNLOADER_TIMEOUT_S GREATER 0)
        set(_timeout_s "${DOWNLOADER_TIMEOUT_S}")
    else()
        set(_timeout_s 300)
    endif()
    if(DEFINED DOWNLOADER_INACTIVE_TIMEOUT_S AND DOWNLOADER_INACTIVE_TIMEOUT_S GREATER 0)
        set(_inactive_timeout_s "${DOWNLOADER_INACTIVE_TIMEOUT_S}")
    else()
        set(_inactive_timeout_s 60)
    endif()

    set("${status_var}" "1" PARENT_SCOPE)

    while(_num_retries_left GREATER 0)
        math(EXPR _num_retries_left "${_num_retries_left} - 1")

        file(REMOVE "${_checksum_download_file}" "${_download_file}")

        file(DOWNLOAD "${url_checksum}" "${_checksum_download_file}"
            TLS_VERIFY ON
            STATUS _status
            TIMEOUT "${_timeout_s}"
        )
        list(GET _status 0 _status_num)
        if(NOT _status_num EQUAL 0)
            file(REMOVE "${_checksum_download_file}")
            message(STATUS "Status error: ${_status}")
            set("${status_var}" "${_status_num}" PARENT_SCOPE)
            continue()
        endif()

        file(READ "${_checksum_download_file}" _file_checksum)
        file(REMOVE "${_checksum_download_file}")
        string(STRIP "${_file_checksum}" _file_checksum)
        string(REGEX MATCH "^[0-9a-fA-F]+" _file_checksum "${_file_checksum}")
        string(TOLOWER "${_file_checksum}" _file_checksum)
        string(LENGTH "${_file_checksum}" _file_checksum_len)
        if(NOT _file_checksum_len EQUAL 64)
            message(STATUS "Downloaded checksum file does not contain a valid SHA-256 hash: ${url_checksum}")
            set("${status_var}" "99" PARENT_SCOPE)
            continue()
        endif()

        if(EXISTS "${output}")
            file(SHA256 "${output}" _existing_checksum)
            if(_existing_checksum STREQUAL _file_checksum)
                file(WRITE "${_sha256_file}.download" "${_file_checksum}\n")
                file(RENAME "${_sha256_file}.download" "${_sha256_file}")
                get_filename_component(_filename "${output}" NAME)
                message(STATUS "File already downloaded and verified (resources): ${_filename}")
                set("${status_var}" "0" PARENT_SCOPE)
                return()
            endif()
            message(STATUS "Existing unverified file checksum mismatch, re-downloading: ${output}")
            file(REMOVE "${output}" "${_sha256_file}")
        endif()

        file(DOWNLOAD "${url}" "${_download_file}"
            TLS_VERIFY ON
            INACTIVITY_TIMEOUT "${_inactive_timeout_s}"
            STATUS _status
            TIMEOUT "${_timeout_s}"
            SHOW_PROGRESS
        )
        list(GET _status 0 _status_num)
        if(NOT _status_num EQUAL 0)
            file(REMOVE "${_download_file}")
            message(STATUS "Status error: ${_status}")
            set("${status_var}" "${_status_num}" PARENT_SCOPE)
            continue()
        endif()

        file(SHA256 "${_download_file}" _downloaded_checksum)
        if(NOT (_downloaded_checksum STREQUAL _file_checksum))
            file(REMOVE "${_download_file}")
            message(STATUS "Downloaded file checksum mismatch: ${_downloaded_checksum} != ${_file_checksum}")
            set("${status_var}" "99" PARENT_SCOPE)
            continue()
        endif()

        file(REMOVE "${output}" "${_sha256_file}")
        file(RENAME "${_download_file}" "${output}")
        file(WRITE "${_sha256_file}.download" "${_file_checksum}\n")
        file(RENAME "${_sha256_file}.download" "${_sha256_file}")

        set("${status_var}" "0" PARENT_SCOPE)
        break()
    endwhile()
endfunction()
