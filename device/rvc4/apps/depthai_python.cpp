#include <Python.h>

extern "C" void depthai_bindings_init();

int main(int argc, char** argv) {
    depthai_bindings_init();  // Links the depthai module, which is then a built-in module of this interpreter
    return Py_BytesMain(argc, argv);
}
