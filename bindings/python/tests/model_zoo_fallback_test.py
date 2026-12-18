import json
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from threading import Thread
from urllib.parse import parse_qsl, urlsplit

import depthai as dai
import pytest


MISSING_EXPORT = "The model 'Example' is not available for platform 'RVC2NG'. Available platforms: RVC2, RVC4."


@pytest.fixture
def zoo(monkeypatch):
    for key in ("NO_PROXY", "no_proxy"):
        monkeypatch.setenv(key, "127.0.0.1")
    monkeypatch.setenv("DEPTHAI_ZOO_INTERNET_CHECK", "1")
    monkeypatch.delenv("DEPTHAI_HUB_API_KEY", raising=False)
    requests = []
    errors = {}

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            url = urlsplit(self.path)
            status = 200
            if url.path == "/health":
                body = b"ok"
            elif url.path == "/download":
                query = dict(parse_qsl(url.query))
                platform = query["platform"]
                requests.append((query, self.headers.get("Authorization")))
                if platform in errors:
                    status, detail = errors[platform]
                    body = json.dumps({"detail": detail}).encode()
                else:
                    body = json.dumps({"hash": platform, "download_links": [f"{base}/{platform}.tar.xz"]}).encode()
            elif url.path in errors:
                status, detail = errors[url.path]
                body = json.dumps({"detail": detail}).encode()
            else:
                body = url.path.encode()
            self.send_response(status)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass

    health = dai.modelzoo.getHealthEndpoint()
    download = dai.modelzoo.getDownloadEndpoint()
    with HTTPServer(("127.0.0.1", 0), Handler) as server:
        base = f"http://127.0.0.1:{server.server_port}"
        thread = Thread(target=server.serve_forever, args=(0.01,), daemon=True)
        thread.start()
        try:
            dai.modelzoo.setHealthEndpoint(base + "/health")
            dai.modelzoo.setDownloadEndpoint(base + "/download")
            yield errors, requests
        finally:
            dai.modelzoo.setHealthEndpoint(health)
            dai.modelzoo.setDownloadEndpoint(download)
            server.shutdown()
            thread.join()


def test_rvc2ng_fallback_keeps_the_rvc2_cache_separate(zoo, tmp_path, capfd):
    errors, requests = zoo
    errors["RVC2NG"] = (404, MISSING_EXPORT)
    slug = "luxonis/example:variant"
    description = dai.NNModelDescription(slug, "RVC2NG", modelPrecisionType="FP16")

    def get(model):
        return Path(dai.getModelFromZoo(model, cacheDirectory=tmp_path, apiKey="test-key"))

    fallback = get(description)
    assert fallback.read_bytes() == b"/RVC2.tar.xz"
    assert dai.NNModelDescription.fromYamlFile(fallback.parent / "model.yaml").platform == "RVC2"
    assert description.platform == "RVC2NG"
    assert requests == [
        ({"slug": slug, "platform": platform, "modelPrecisionType": "FP16"}, "Bearer test-key")
        for platform in ("RVC2NG", "RVC2")
    ]
    warning = capfd.readouterr().out
    assert warning.count("falling back to RVC2") == 1
    assert slug in warning and "RVC2NG" in warning
    assert get(dai.NNModelDescription(slug, "RVC2", modelPrecisionType="FP16")) == fallback

    errors.clear()
    requests.clear()
    native = get(description)
    assert native.read_bytes() == b"/RVC2NG.tar.xz"
    assert native.parent != fallback.parent
    assert [query["platform"] for query, _ in requests] == ["RVC2NG"]
    assert "falling back" not in capfd.readouterr().out


@pytest.mark.parametrize("platform, status, detail", [
    ("RVC2NG", 404, "No public model found with that slug."),
    ("RVC2NG", 404, {"message": "Unexpected response format"}),
    ("RVC2NG", 403, "Forbidden"),
    ("RVC2NG", 503, "Service unavailable"),
    ("RVC4", 404, MISSING_EXPORT.replace("RVC2NG", "RVC4")),
])
def test_unrelated_zoo_errors_are_propagated(zoo, tmp_path, platform, status, detail):
    errors, requests = zoo
    errors[platform] = (status, detail)
    with pytest.raises(RuntimeError, match=f"HTTP status code: {status}"):
        dai.getModelFromZoo(dai.NNModelDescription("luxonis/example", platform), cacheDirectory=tmp_path)
    assert [query["platform"] for query, _ in requests] == [platform]


def test_missing_native_file_is_a_download_error(zoo, tmp_path):
    errors, requests = zoo
    errors["/RVC2NG.tar.xz"] = (404, MISSING_EXPORT)
    with pytest.raises(RuntimeError, match="error while downloading the model"):
        dai.getModelFromZoo(dai.NNModelDescription("luxonis/example", "RVC2NG"), cacheDirectory=tmp_path)
    assert [query["platform"] for query, _ in requests] == ["RVC2NG"]


def test_failed_rvc2_lookup_reports_the_error_once(zoo, tmp_path):
    errors, requests = zoo
    errors["RVC2NG"] = (404, MISSING_EXPORT)
    errors["RVC2"] = (404, "No matching RVC2 export")
    with pytest.raises(RuntimeError, match="No matching RVC2 export"):
        dai.getModelFromZoo(dai.NNModelDescription("luxonis/example", "RVC2NG"), cacheDirectory=tmp_path)
    assert [query["platform"] for query, _ in requests] == ["RVC2NG", "RVC2"]
