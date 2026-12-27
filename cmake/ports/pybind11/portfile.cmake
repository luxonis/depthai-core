vcpkg_from_github(
    OUT_SOURCE_PATH SOURCE_PATH
    REPO pybind/pybind11
    # Upstream snapshot including the shared_from_this lifetime fix (#6163) and stable ABI support (#6198).
    REF 84867069ea3dbd0fb5c3a5415a778e969ab66e69
    SHA512 ad476df0f2e14efa8712b7fa6be309cddc7ccfa93b1bc8a7a5acd54dabc14818f73ce2694da5a98850fbfb9c8d2bc1a4be9e5e1923ce78855100fbb3f56e17a1
    HEAD_REF master
)
vcpkg_cmake_configure(
    SOURCE_PATH "${SOURCE_PATH}"
    OPTIONS
        -DPYBIND11_TEST=OFF
        # Disable all Python searching, Python required only for tests
        -DPYBIND11_NOPYTHON=ON
)

vcpkg_cmake_install()
vcpkg_cmake_config_fixup(CONFIG_PATH "share/cmake/pybind11")
vcpkg_fixup_pkgconfig()

file(REMOVE_RECURSE "${CURRENT_PACKAGES_DIR}/debug/")

file(INSTALL "${CMAKE_CURRENT_LIST_DIR}/usage" DESTINATION "${CURRENT_PACKAGES_DIR}/share/${PORT}")
vcpkg_install_copyright(FILE_LIST "${SOURCE_PATH}/LICENSE")
