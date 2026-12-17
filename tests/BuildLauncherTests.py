"""Offline checks for the Windows launcher and interrupted downloads."""
import hashlib
import io
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

root = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(root / "tools/windows"), str(root / "tools")]
with patch.dict(os.environ, {"SystemRoot": os.environ.get("SystemRoot", "C:/Windows")}):
    import build
import prepare_gmsh as gmsh


class BuildTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory(prefix="cgcs build ")
        self.addCleanup(directory.cleanup)
        self.folder = Path(directory.name)

    def test_verified_cache_works_offline(self):
        file = self.folder / "archive.zip"
        file.write_bytes(b"cached")
        with patch("urllib.request.urlopen", side_effect=AssertionError):
            build.fetch("https://example.invalid/archive.zip", file, hashlib.sha256(b"cached").hexdigest())

    def test_bad_download_does_not_replace_existing_file(self):
        file = self.folder / "archive.zip"
        file.write_bytes(b"old")
        with patch("urllib.request.urlopen", return_value=io.BytesIO(b"wrong")):
            with self.assertRaisesRegex(RuntimeError, "Checksum"):
                build.fetch("https://example.invalid/archive.zip", file, "0" * 64)
        self.assertEqual(file.read_bytes(), b"old")

    def test_no_unattended_compiler_installation(self):
        with patch.object(sys, "stdin", io.StringIO("y\n")), patch.object(build, "fetch") as fetch:
            with self.assertRaises(RuntimeError):
                build.install_msvc()
            fetch.assert_not_called()

    def test_adopt_exact_vcpkg_baseline_without_checkout(self):
        for name in ("vcpkg.exe", "scripts/buildsystems/vcpkg.cmake"):
            path = self.folder / name
            path.parent.mkdir(exist_ok=True, parents=True)
            path.touch()
        with patch.dict(os.environ, VCPKG_ROOT=str(self.folder)), patch.object(build, "run") as run, \
                patch.object(build, "read", return_value=build.BASELINE):
            self.assertEqual(build.get_vcpkg("git"), self.folder.resolve())
            run.assert_not_called()

    def test_reuse_requires_all_gmsh_files_and_source(self):
        installed = self.folder / "gmsh"
        installed.mkdir()
        source = self.folder / gmsh.SOURCE
        source.write_bytes(b"test source")
        expected = {name: hashlib.sha256(name.encode()).hexdigest() for name in gmsh.STAGED}
        for name in expected:
            (installed / name).write_bytes(name.encode())
        with patch.object(gmsh, "STAGED", expected), patch.object(gmsh, "fetch", return_value=source) as fetch:
            gmsh.prepare(self.folder, installed, self.folder / "dist")
            fetch.assert_called_once_with("src/" + gmsh.SOURCE, self.folder)
            self.assertEqual((self.folder / "dist" / gmsh.SOURCE).read_bytes(), b"test source")
            (installed / "LICENSE.txt").unlink()
            self.assertFalse(gmsh.verified_install(installed))
            (installed / "LICENSE.txt").write_bytes(b"LICENSE.txt")
            (installed / "gmsh.exe").write_bytes(b"unexpected")
            self.assertFalse(gmsh.verified_install(installed))

    def test_resume_or_restart_gmsh(self):
        content = b"abcdef"
        for status, data in [(206, b"def"), (200, content)]:
            with self.subTest(status=status):
                path = "file" + str(status)
                (self.folder / (path + ".part")).write_bytes(b"abc")
                response = io.BytesIO(data)
                response.status = status
                response.headers = {"Content-Length": str(len(data)), "Content-Range": "bytes 3-5/6"}
                with patch.dict(gmsh.DIGESTS, {path: hashlib.sha256(content).hexdigest()}), \
                        patch("urllib.request.urlopen", return_value=response) as open_url:
                    result = gmsh.fetch(path, self.folder)
                    self.assertEqual(open_url.call_args.args[0].get_header("Range"), "bytes=3-")
                    self.assertEqual(result.read_bytes(), content)


if __name__ == "__main__":
    unittest.main()
