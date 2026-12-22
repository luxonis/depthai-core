cmake_minimum_required(VERSION 3.5)

# Parse out arguments
foreach(_arg RANGE ${CMAKE_ARGC})
    if(append)
        list(APPEND arguments "${CMAKE_ARGV${_arg}}")
    endif()

    if("${CMAKE_ARGV${_arg}}" STREQUAL "-P")
        set(append true)
        message(status "found -P")
    endif()
endforeach()
list(REMOVE_AT arguments 0)
if(arguments)
    list(GET arguments 0 first_argument)
    if(first_argument STREQUAL "--")
        list(REMOVE_AT arguments 0)
    endif()
endif()

message(STATUS "arguments: ${arguments}")

# Name the executed command in the messages below
if(NOT PATH_TO_TEST_EXECUTABLE)
    list(GET arguments 0 PATH_TO_TEST_EXECUTABLE)
endif()

# Check if ENV variable TEST_TIMEOUT is set and use that rather than TIMEOUT_SECONDS
if(DEFINED ENV{TEST_TIMEOUT} AND NOT DEFINED FORCE_TIMEOUT_SECONDS)
    message(STATUS "Overriding timeout: ${TIMEOUT_SECONDS} with $ENV{TEST_TIMEOUT}")
    set(TIMEOUT_SECONDS $ENV{TEST_TIMEOUT})
endif()

# Check if FORCE_TIMEOUT_SECONDS is set, in that case respect that option
if(FORCE_TIMEOUT_SECONDS)
    message(STATUS "Forcing timeout of ${FORCE_TIMEOUT_SECONDS} seconds")
    set(TIMEOUT_SECONDS ${FORCE_TIMEOUT_SECONDS})
endif()

# Execute the example (SIGTERM for now, could be improved with SIGINT -> SIGKILL)
if(TIMEOUT_SECONDS GREATER 0)
    execute_process(COMMAND ${arguments} TIMEOUT ${TIMEOUT_SECONDS} RESULT_VARIABLE error_variable)
else()
    execute_process(COMMAND ${arguments} RESULT_VARIABLE error_variable)
endif()

message(STATUS "After process executed, ${PATH_TO_TEST_EXECUTABLE} produced the following exit code: ${error_variable}")

if(error_variable MATCHES "timeout")
    # The examples run in test_wrapper, which stops them after its own (shorter) timeout.
    # Reaching this timeout means that the command hung, which must not be reported as success.
    message(FATAL_ERROR "${PATH_TO_TEST_EXECUTABLE} did not finish within ${TIMEOUT_SECONDS} seconds (${error_variable})")
elseif(error_variable EQUAL 128 OR error_variable EQUAL 124 OR error_variable EQUAL 9)
    # Okay
elseif(NOT error_variable)
    # return code == 0, also okay
elseif(error_variable EQUAL 125)
    message(STATUS "No device available, ${PATH_TO_TEST_EXECUTABLE} skipped")
elseif(error_variable EQUAL 133 OR error_variable MATCHES "Child killed")
    # sigkill, return fatal error but mark the issue
    message(FATAL_ERROR "${PATH_TO_TEST_EXECUTABLE} had to be forcefully killed because it did not stop after SIGINT")
else()
    # not timeout and error code != 0, not okay
    message(FATAL_ERROR "${PATH_TO_TEST_EXECUTABLE} produced an error (${error_variable}) while running")
endif()

