import depthai as dai
import pytest


def test_scrfd_parser_api():
    assert dai.node.SCRFDParser.Properties is dai.SCRFDParserProperties
    for field in ("initialConfig", "outputLayerNames", "inputSize", "featStrideFpn", "numAnchors", "labelNames"):
        assert hasattr(dai.SCRFDParserProperties, field)

    with dai.Pipeline(createImplicitDevice=False) as pipeline:
        parser = pipeline.create(dai.node.SCRFDParser)
        assert isinstance(parser.initialConfig, dai.SCRFDParserConfig)
        assert parser.initialConfig.validate()
        assert parser.runOnHost()


def test_scrfd_parser_beta_names_are_deprecated_aliases():
    if not hasattr(dai, "beta"):
        pytest.skip("depthai is built without the beta API")

    with pytest.warns(FutureWarning, match=r"depthai\.beta\.node\.SCRFDParser is deprecated, use depthai\.node\.SCRFDParser"):
        assert dai.beta.node.SCRFDParser is dai.node.SCRFDParser
    with pytest.warns(FutureWarning, match=r"use depthai\.SCRFDParserConfig"):
        assert dai.beta.SCRFDParserConfig is dai.SCRFDParserConfig
    with pytest.warns(FutureWarning, match=r"use depthai\.SCRFDParserProperties"):
        assert dai.beta.SCRFDParserProperties is dai.SCRFDParserProperties

    with dai.Pipeline(createImplicitDevice=False) as pipeline:
        with pytest.warns(FutureWarning):
            parser = pipeline.create(dai.beta.node.SCRFDParser)
        assert isinstance(parser, dai.node.SCRFDParser)
