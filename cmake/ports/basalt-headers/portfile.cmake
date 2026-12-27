vcpkg_from_github(
    OUT_SOURCE_PATH SOURCE_PATH
    REPO luxonis/basalt-headers
    REF 149ef97fb33f934f129b5c5947897d537b7cdc50
    SHA512 77979c3442d398e5b47c10de4f4faeece968630aa2096e355931db9edf7f762bd46cf43acb6589561088b5f4d2dea953de9754ad54e8cdc38f14b205ac774714
    HEAD_REF vcpkg_deps
)
vcpkg_cmake_configure(
    SOURCE_PATH "${SOURCE_PATH}"
)

vcpkg_cmake_install()

vcpkg_cmake_config_fixup(CONFIG_PATH "lib/cmake/basalt-headers")
file(REMOVE_RECURSE "${CURRENT_PACKAGES_DIR}/debug/include")
file(REMOVE_RECURSE "${CURRENT_PACKAGES_DIR}/debug/lib" "${CURRENT_PACKAGES_DIR}/lib")
file(REMOVE_RECURSE "${CURRENT_PACKAGES_DIR}/debug")
vcpkg_install_copyright(FILE_LIST "${SOURCE_PATH}/LICENSE")
