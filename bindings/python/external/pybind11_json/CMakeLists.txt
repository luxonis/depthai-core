# pybind11_json library
# Vendored from https://github.com/pybind/pybind11_json release 0.2.15 (commit 32043f4)
add_library(pybind11_json INTERFACE)
target_include_directories(pybind11_json INTERFACE "${CMAKE_CURRENT_LIST_DIR}/include")
