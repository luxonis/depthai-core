cmake_minimum_required(VERSION 3.10)

find_package(Protobuf REQUIRED)

# Print out where Protobuf was found
message(STATUS "Found Protobuf: ${Protobuf_DIR}")

if(NOT EXISTS "${Protobuf_PROTOC_EXECUTABLE}")
    message(FATAL_ERROR "Protobuf_PROTOC_EXECUTABLE is missing: '${Protobuf_PROTOC_EXECUTABLE}'")
endif()
if(TARGET protobuf::protoc)
    set_property(TARGET protobuf::protoc APPEND PROPERTY IMPORTED_CONFIGURATIONS RELWITHDEBINFO DEBUG MINSIZEREL)
    set_target_properties(protobuf::protoc PROPERTIES
        IMPORTED_LOCATION "${Protobuf_PROTOC_EXECUTABLE}"
        IMPORTED_LOCATION_RELEASE "${Protobuf_PROTOC_EXECUTABLE}"
        IMPORTED_LOCATION_RELWITHDEBINFO "${Protobuf_PROTOC_EXECUTABLE}"
        IMPORTED_LOCATION_DEBUG "${Protobuf_PROTOC_EXECUTABLE}"
        IMPORTED_LOCATION_MINSIZEREL "${Protobuf_PROTOC_EXECUTABLE}")
endif()
message(STATUS "Using protoc: ${Protobuf_PROTOC_EXECUTABLE}")

set(PROTO_DIR ${CMAKE_CURRENT_SOURCE_DIR})

file(GLOB MESSAGES_PROTOS "${PROTO_DIR}/*.proto")

set(MESSAGES_SRCS)
set(MESSAGES_HDRS)

set(PROTO_GEN_DIR ${CMAKE_BINARY_DIR}/include/depthai/schemas)

file(MAKE_DIRECTORY ${PROTO_GEN_DIR})

foreach(proto_file ${MESSAGES_PROTOS})
    get_filename_component(basename ${proto_file} NAME_WE)
    set(generated_files ${PROTO_GEN_DIR}/${basename}.pb.cc ${PROTO_GEN_DIR}/${basename}.pb.h)

    list(APPEND MESSAGES_SRCS ${PROTO_GEN_DIR}/${basename}.pb.cc)
    list(APPEND MESSAGES_HDRS ${PROTO_GEN_DIR}/${basename}.pb.h)

    add_custom_command(
        OUTPUT ${generated_files}
        COMMAND "${Protobuf_PROTOC_EXECUTABLE}" --cpp_out=${PROTO_GEN_DIR} -I ${PROTO_DIR} ${proto_file}
        DEPENDS ${proto_file}
        COMMENT "Generating ${generated_files} from ${proto_file}"
        VERBATIM
    )
endforeach()

add_library(messages STATIC ${MESSAGES_SRCS})

target_link_libraries(messages protobuf::libprotobuf)

target_include_directories(messages PUBLIC
    $<BUILD_INTERFACE:${CMAKE_BINARY_DIR}/include/>
    $<INSTALL_INTERFACE:include/schemas>
)

