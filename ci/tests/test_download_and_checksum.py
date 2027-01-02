import hashlib
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


REPO_ROOT = Path(__file__).resolve().parents[2]
CMAKE_SCRIPT = REPO_ROOT / "cmake" / "DownloadAndChecksum.cmake"
BOOTLOADER_SCRIPT = REPO_ROOT / "cmake" / "DepthaiBootloaderDownloader.cmake"


def _sha256_hex(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


@unittest.skipUnless(shutil.which("cmake"), "cmake executable required")
class DownloadAndChecksumTests(unittest.TestCase):
    def _run_download(self, tmp: Path, url: str, url_checksum: str, output: Path, retries: int = 2):
        driver = tmp / "run_download.cmake"
        driver.write_text(
            f"""
set(DOWNLOADER_RETRY_NUM {retries})
set(DOWNLOADER_TIMEOUT_S 10)
set(DOWNLOADER_INACTIVE_TIMEOUT_S 10)
include("{CMAKE_SCRIPT.as_posix()}")
DownloadAndChecksum("{url}" "{url_checksum}" "{output.as_posix()}" dl_status)
message(STATUS "RESULT_STATUS=${{dl_status}}")
""",
            encoding="utf-8",
        )
        proc = subprocess.run(["cmake", "-P", str(driver)], capture_output=True, text=True)
        self.assertEqual(proc.returncode, 0, f"cmake -P failed:\nSTDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}")
        for line in proc.stdout.splitlines():
            if "RESULT_STATUS=" in line:
                return int(line.split("RESULT_STATUS=", 1)[1].strip()), proc.stdout
        self.fail(f"RESULT_STATUS not found in stdout:\n{proc.stdout}")

    def test_fresh_download_and_verified_cache_reuse(self):
        with tempfile.TemporaryDirectory() as td:
            tmp = Path(td)
            payload = b"valid-firmware-archive-bytes"
            remote_file = tmp / "remote.bin"
            remote_sha = tmp / "remote.bin.sha256"
            remote_file.write_bytes(payload)
            remote_sha.write_text(f"{_sha256_hex(payload)}\n", encoding="utf-8")

            output = tmp / "cache" / "artifact.bin"
            status, _ = self._run_download(tmp, remote_file.as_uri(), remote_sha.as_uri(), output)
            self.assertEqual(status, 0)
            self.assertEqual(output.read_bytes(), payload)
            self.assertTrue(output.with_name(output.name + ".sha256").is_file())
            self.assertFalse(output.with_name(output.name + ".download").exists())
            self.assertFalse(output.with_name(output.name + ".checksum.download").exists())

            remote_file.unlink()
            remote_sha.unlink()
            status2, _ = self._run_download(tmp, remote_file.as_uri(), remote_sha.as_uri(), output)
            self.assertEqual(status2, 0)
            self.assertEqual(output.read_bytes(), payload)

    def test_corrupted_cached_file_is_not_accepted(self):
        with tempfile.TemporaryDirectory() as td:
            tmp = Path(td)
            payload = b"original-good-firmware"
            remote_file = tmp / "remote.bin"
            remote_sha = tmp / "remote.bin.sha256"
            remote_file.write_bytes(payload)
            remote_sha.write_text(f"{_sha256_hex(payload)}\n", encoding="utf-8")

            output = tmp / "cache" / "artifact.bin"
            status, _ = self._run_download(tmp, remote_file.as_uri(), remote_sha.as_uri(), output)
            self.assertEqual(status, 0)

            output.write_bytes(b"truncated")
            status2, _ = self._run_download(tmp, remote_file.as_uri(), remote_sha.as_uri(), output)
            self.assertEqual(status2, 0)
            self.assertEqual(output.read_bytes(), payload)

    def test_unverified_partial_file_without_sidecar_is_rejected_and_replaced(self):
        with tempfile.TemporaryDirectory() as td:
            tmp = Path(td)
            payload = b"complete-firmware-content"
            remote_file = tmp / "remote.bin"
            remote_sha = tmp / "remote.bin.sha256"
            remote_file.write_bytes(payload)
            remote_sha.write_text(f"{_sha256_hex(payload)}\n", encoding="utf-8")

            output = tmp / "artifact.bin"
            output.write_bytes(b"corrupt-partial")

            missing_sha = (tmp / "missing.sha256").as_uri()
            status_offline, _ = self._run_download(tmp, remote_file.as_uri(), missing_sha, output, retries=1)
            self.assertNotEqual(status_offline, 0)

            status_retry, _ = self._run_download(tmp, remote_file.as_uri(), remote_sha.as_uri(), output, retries=1)
            self.assertEqual(status_retry, 0)
            self.assertEqual(output.read_bytes(), payload)

    def test_valid_legacy_file_without_sidecar_is_verified_and_heals_sidecar(self):
        with tempfile.TemporaryDirectory() as td:
            tmp = Path(td)
            payload = b"legacy-valid-firmware"
            remote_sha = tmp / "remote.bin.sha256"
            remote_sha.write_text(f"{_sha256_hex(payload)}\n", encoding="utf-8")

            output = tmp / "artifact.bin"
            output.write_bytes(payload)

            missing_payload = (tmp / "missing.bin").as_uri()
            status, _ = self._run_download(tmp, missing_payload, remote_sha.as_uri(), output, retries=1)
            self.assertEqual(status, 0)
            self.assertEqual(output.read_bytes(), payload)
            self.assertTrue(output.with_name(output.name + ".sha256").is_file())

    def test_checksum_mismatch_removes_staging_and_leaves_no_output(self):
        with tempfile.TemporaryDirectory() as td:
            tmp = Path(td)
            remote_file = tmp / "remote.bin"
            remote_sha = tmp / "remote.bin.sha256"
            remote_file.write_bytes(b"tampered-bytes")
            remote_sha.write_text("0" * 64 + "\n", encoding="utf-8")

            output = tmp / "artifact.bin"
            status, _ = self._run_download(tmp, remote_file.as_uri(), remote_sha.as_uri(), output, retries=1)
            self.assertEqual(status, 99)
            self.assertFalse(output.exists())
            self.assertFalse(output.with_name(output.name + ".download").exists())
            self.assertFalse(output.with_name(output.name + ".sha256").exists())

            status2, _ = self._run_download(tmp, remote_file.as_uri(), remote_sha.as_uri(), output, retries=1)
            self.assertEqual(status2, 99)
            self.assertFalse(output.exists())

    def test_missing_checksum_url_fails_cleanly_before_file_read(self):
        with tempfile.TemporaryDirectory() as td:
            tmp = Path(td)
            remote_file = tmp / "remote.bin"
            remote_file.write_bytes(b"payload")
            output = tmp / "artifact.bin"

            status, _ = self._run_download(
                tmp, remote_file.as_uri(), (tmp / "nonexistent.sha256").as_uri(), output, retries=1
            )
            self.assertNotEqual(status, 0)
            self.assertFalse(output.exists())
            self.assertFalse(output.with_name(output.name + ".checksum.download").exists())

    def test_missing_payload_url_leaves_no_output_on_disk(self):
        with tempfile.TemporaryDirectory() as td:
            tmp = Path(td)
            remote_sha = tmp / "remote.bin.sha256"
            remote_sha.write_text(_sha256_hex(b"expected") + "\n", encoding="utf-8")
            output = tmp / "artifact.bin"

            status, _ = self._run_download(
                tmp, (tmp / "missing.bin").as_uri(), remote_sha.as_uri(), output, retries=1
            )
            self.assertNotEqual(status, 0)
            self.assertFalse(output.exists())
            self.assertFalse(output.with_name(output.name + ".download").exists())

    def test_bootloader_downloader_uses_shared_download_and_checksum(self):
        text = BOOTLOADER_SCRIPT.read_text(encoding="utf-8")
        self.assertIn("DownloadAndChecksum.cmake", text)
        self.assertNotIn("function(DownloadAndChecksum", text)
        with tempfile.TemporaryDirectory() as td:
            driver = Path(td) / "parse_bootloader.cmake"
            driver.write_text(f'include("{BOOTLOADER_SCRIPT.as_posix()}")\n', encoding="utf-8")
            proc = subprocess.run(["cmake", "-P", str(driver)], capture_output=True, text=True)
            self.assertEqual(proc.returncode, 0, proc.stderr)


if __name__ == "__main__":
    unittest.main()
