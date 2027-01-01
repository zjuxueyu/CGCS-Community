"""File-level release updates. Uses temporary folders only; never registers an installation."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import zipfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import package_windows as pkg


class DeltaTests(unittest.TestCase):
    def setUp(self):
        area = tempfile.TemporaryDirectory(prefix="cgcs delta ")
        self.addCleanup(area.cleanup)
        self.stage = Path(area.name)
        self.old = self.stage / "old.zip"
        self.full = self.stage / "new.zip"
        self.items = {}
        with zipfile.ZipFile(self.old, "w") as z:
            z.writestr("CGCS/cgcs.exe", b"old")
            z.writestr("CGCS/core/base.dll", b"same")
            z.writestr("CGCS/obsolete.txt", b"removed")
        with zipfile.ZipFile(self.full, "w") as z:
            for name, data in (("cgcs.exe", b"new"), ("core/base.dll", b"same"),
                               ("examples/01-Robot.cgcs", b"sample")):
                path = self.stage / "new" / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(data)
                self.items[name] = path
                z.write(path, "CGCS/" + name)

    def make_delta(self):
        hashes = {name: pkg.sha(path) for name, path in self.items.items()}
        return pkg.write_delta(self.stage, self.old, "0.12.0", self.items, hashes)

    def test_changed_and_new_files_only(self):
        self.make_delta()
        with zipfile.ZipFile(self.stage / "delta.zip") as z:
            self.assertEqual(set(z.namelist()), {"CGCS/cgcs.exe", "CGCS/examples/01-Robot.cgcs"})
            self.assertEqual(z.read("CGCS/cgcs.exe"), b"new")

    def test_validate_version(self):
        pkg.validate_upgrade("0.9.4", "0.10.0")
        for old in ("0.12.1", "0.12.2", "x.y.z", "../bad", "0.12.00"):
            with self.subTest(old=old), self.assertRaises(ValueError):
                pkg.validate_upgrade(old, "0.12.1")

    def test_unsafe_paths(self):
        for name in ("../outside", "x/./y", "/temp", "a\\b", "a//b", "C:/file", "CON.txt", "a:stream", "b."):
            with self.subTest(name=name), self.assertRaises(ValueError):
                pkg.safe_name(name)

    def test_duplicate_windows_paths(self):
        with zipfile.ZipFile(self.old, "a") as z:
            z.writestr("CGCS/CORE/Base.dll", b"case collision")
        with self.assertRaisesRegex(ValueError, "Duplicate"):
            self.make_delta()

    def test_mislabeled_base(self):
        with zipfile.ZipFile(self.old, "a") as z:
            z.writestr("CGCS/README.md", b"/releases/download/v0.11.0/CGCS_Setup.exe")
        with self.assertRaisesRegex(ValueError, "base-version"):
            self.make_delta()

    @unittest.skipUnless(os.name == "nt", "Windows .NET Framework compiler required")
    def test_installer_success_and_rollback(self):
        setup = self.stage / "CGCS_Setup.exe"
        pkg.build_installers(self.stage, self.items, self.full, setup, "0.12.1", self.old, "0.12.0")
        update = self.stage / "CGCS-Update-0.12.0-to-0.12.1.exe"
        source = self.stage / "previous"
        sandbox = self.stage / "sandbox"
        sandbox.mkdir()
        env = dict(os.environ, TEMP=str(sandbox), TMP=str(sandbox))
        project = source / "local.cgcs"
        project.write_bytes(b"personal")

        def run(path, result):
            proc = subprocess.run([update, "--self-test", "--source-dir", str(path)],
                                  env=env, capture_output=True, timeout=45)
            self.assertEqual(proc.returncode, result, proc.stderr)
            self.assertEqual(list(sandbox.iterdir()), [])
            self.assertEqual(project.read_bytes(), b"personal")

        run(source, 0)
        run("relative", 1)
        (source / "core/base.dll").write_bytes(b"modified")
        run(source, 1)
        self.assertEqual((source / "core/base.dll").read_bytes(), b"modified")
        (source / "core/base.dll").write_bytes(b"same")
        (source / "cgcs.exe").write_bytes(b"other version")
        run(source, 1)


if __name__ == "__main__":
    unittest.main()
