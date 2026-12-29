import depthai as dai
import pytest


def test_blob_version_lookup():
    V = dai.OpenVINO.Version
    assert dai.OpenVINO.getBlobVersion(majorVersion=2021, minorVersion=4) == V.VERSION_2021_4
    assert dai.OpenVINO.getBlobSupportedVersions(majorVersion=2021, minorVersion=4) == [V.VERSION_2021_4, V.VERSION_UNIVERSAL]
    assert dai.OpenVINO.getBlobLatestSupportedVersion(majorVersion=2021, minorVersion=4) == V.VERSION_UNIVERSAL
    with pytest.raises(IndexError):
        dai.OpenVINO.getBlobVersion(0, 0)
