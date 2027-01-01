#include "ndarray_converter.h"

#ifdef Py_LIMITED_API
    #undef PyArray_GETCONTIGUOUS
    #define PyArray_GETCONTIGUOUS(m) \
        (PyArray_ISCONTIGUOUS(m) ? (Py_INCREF(reinterpret_cast<PyObject*>(m)), (m)) : reinterpret_cast<PyArrayObject*>(PyArray_Copy(m)))
#endif

#include <ndarray_converter.cpp>
