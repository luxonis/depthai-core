# This script downloads depthai device side artifacts
include("${CMAKE_CURRENT_LIST_DIR}/DownloadAndChecksum.cmake")

function(DepthaiBootloaderDownload)

    set(DOWNLOADER_BASE_URL "https://artifacts.luxonis.com/artifactory")

    set(DOWNLOADER_REPO_SNAPSHOT "luxonis-myriad-snapshot-local")
    set(DOWNLOADER_REPO_RELEASE "luxonis-myriad-release-local")

    set(DOWNLOADER_ARTIFACT_PREFIX "depthai-bootloader")

    set(DOWNLOADER_TIMEOUT_S 300)
    set(DOWNLOADER_INACTIVE_TIMEOUT_S 60)
    set(DOWNLOADER_RETRY_NUM 5)

    set(_depthai_bootloader_shared_commit ${ARGV0})
    set(_enforce_depthai_bootloader_shared_commit ${ARGV1})
    set(folder "${ARGV2}")
    set(output_list_var "${ARGV3}")
    set(maturity "${ARGV4}")
    set(commit_version_arg "${ARGV5}")

    message(STATUS "Downloading depthai bootloader")

    #DEBUG
    message(STATUS "folder: ${folder}")
    message(STATUS "maturity: ${maturity}")
    message(STATUS "commit_version_arg: ${commit_version_arg}")

    string(TOLOWER "${maturity}" maturity_lower)

    if("${maturity_lower}" STREQUAL "snapshot")
        set(_selected_repo "${DOWNLOADER_REPO_SNAPSHOT}")
        set(commit ${commit_version_arg})

        string(CONFIGURE "@DOWNLOADER_BASE_URL@/@DOWNLOADER_REPO_SNAPSHOT@/@DOWNLOADER_ARTIFACT_PREFIX@/@commit@" _download_directory_url)

        set(_version_commit_identifier "${commit}")

    elseif(${maturity_lower} STREQUAL "release")
        set(_selected_repo "${DOWNLOADER_REPO_RELEASE}")
        set(version ${commit_version_arg})

        string(CONFIGURE "@DOWNLOADER_BASE_URL@/@DOWNLOADER_REPO_RELEASE@/@DOWNLOADER_ARTIFACT_PREFIX@/@version@" _download_directory_url)

        set(_version_commit_identifier "${version}")
    else()
        message(FATAL_ERROR "Cannot download depthai-bootloader binaries. Maturity level not recognized (${maturity_lower})")
        return()
    endif()

    # Prints error message
    macro(PrintErrorMessage status)
        if(${status} EQUAL 22)
            message(STATUS "Resource not found, check if commit hash is correctly specified.\n")
        elseif(${status} EQUAL 28)
            message(STATUS "Timeout.\n")
        elseif(${status} EQUAL 99)
            message(STATUS "Couldn't retrieve files correctly, checksum mismatch.")
        else()
            message(STATUS "Unknown error.\n")
        endif()
    endmacro()

    if(_depthai_bootloader_shared_commit)
        message(STATUS "bootloader shared commit: ${_depthai_bootloader_shared_commit}")
        DownloadAndChecksum(
            "${_download_directory_url}/depthai-bootloader-shared-commit-hash-${_version_commit_identifier}.txt" # File
            "${_download_directory_url}/depthai-bootloader-shared-commit-hash-${_version_commit_identifier}.txt.sha256" # File checksum
            "${folder}/depthai-bootloader-shared-commit-hash-${_version_commit_identifier}.txt"
            status
        )
        if(${status})

            message(STATUS "Couldn't check if depthai-bootloader-shared codebase matches between device and host")
            if(${_enforce_depthai_bootloader_shared_commit})
                message(FATAL_ERROR "Aborting.\n")
            endif()

        else()

            set(_message_mode WARNING)
            if(${_enforce_depthai_bootloader_shared_commit})
                set(_message_mode FATAL_ERROR)
            endif()

            file(READ "${folder}/depthai-bootloader-shared-commit-hash-${_version_commit_identifier}.txt" _device_depthai_bootloader_shared_commit_hash)
            string(REGEX REPLACE "\n$" "" _device_depthai_bootloader_shared_commit_hash "${_device_depthai_bootloader_shared_commit_hash}")
            string(REGEX REPLACE "\n$" "" _depthai_bootloader_shared_commit "${_depthai_bootloader_shared_commit}")
            string(COMPARE EQUAL "${_device_depthai_bootloader_shared_commit_hash}" "${_depthai_bootloader_shared_commit}" _is_same)

            if(NOT ${_is_same})
                message(${_message_mode} "depthai-bootloader-shared codebases differ between device and host. Enforce (CI): ${_enforce_depthai_bootloader_shared_commit} (device: ${_device_depthai_bootloader_shared_commit_hash}, host: ${_depthai_bootloader_shared_commit}")
            else()
                message(STATUS "depthai-bootloader-shared between device and host MATCH!. (device: ${_device_depthai_bootloader_shared_commit_hash}, host: ${_depthai_bootloader_shared_commit}")
            endif()

        endif()

    endif()

    message(STATUS "Downloading and checking depthai-bootloader-fwp.tar.xz")
    DownloadAndChecksum(
        "${_download_directory_url}/depthai-bootloader-fwp-${_version_commit_identifier}.tar.xz" # File
        "${_download_directory_url}/depthai-bootloader-fwp-${_version_commit_identifier}.tar.xz.sha256" # File checksum
        "${folder}/depthai-bootloader-fwp-${_version_commit_identifier}.tar.xz"
        status
    )
    if(${status})
        message(STATUS "\nCouldn't download depthai-bootloader-fwp.tar.xz\n")
        PrintErrorMessage(${status})
        message(FATAL_ERROR "Aborting.\n")
    endif()
    list(APPEND "${output_list_var}" "${folder}/depthai-bootloader-fwp-${_version_commit_identifier}.tar.xz")

    set("${output_list_var}" "${${output_list_var}}" PARENT_SCOPE)

endfunction()
