# -*- coding: utf-8 -*-
import sys

import pytest

import depthai as dai
from depthai_pybind11_tests import xlink_exceptions as m


@pytest.mark.parametrize("throw,error,bases,text", [
    (m.throw_xlink_error, dai.XLinkError, (RuntimeError,), "Yikes!"),
    (m.throw_xlink_read_error, dai.XLinkReadError, (dai.XLinkError, RuntimeError), "Couldn't read data from stream: 'stream_read' (X_LINK_ERROR)"),
    (m.throw_xlink_write_error, dai.XLinkWriteError, (dai.XLinkError, RuntimeError), "Couldn't write data to stream: 'stream_write' (X_LINK_ERROR)"),
])
def test_xlink_exception_classes(throw, error, bases, text):
    with pytest.raises(RuntimeError) as excinfo:
        throw()
    assert excinfo.type is error
    assert all(issubclass(excinfo.type, base) for base in bases)
    assert str(excinfo.value) == text
