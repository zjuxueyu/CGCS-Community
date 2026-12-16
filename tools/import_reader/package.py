"""Build the offline reader and retain runtime dependency licenses."""
import importlib.metadata
import pathlib
import shutil
import subprocess
import sys

root = pathlib.Path(__file__).resolve().parents[2]
subprocess.run([
    sys.executable, "-m", "PyInstaller", "--noconfirm", "--clean", "--onedir", "--console",
    "--name", "cgcs_document_reader", "--workpath", "build/import-reader-tmp",
    "--specpath", "build/import-reader-spec", "--distpath", "build/import-reader-dist",
    "tools/import_reader/reader.py",
], cwd=root, check=True)
licenses = root / "build/import-reader-dist/cgcs_document_reader/licenses"
licenses.mkdir(exist_ok=True)
for name in ("pypdf", "defusedxml", "pyinstaller", "typing_extensions"):
    distribution = importlib.metadata.distribution(name)
    for entry in distribution.files:
        if entry.name in ("LICENSE", "COPYING.txt"):
            shutil.copyfile(distribution.locate_file(entry), licenses / (name + "-" + entry.name))
shutil.copyfile(pathlib.Path(sys.base_prefix) / "LICENSE.txt", licenses / "Python-LICENSE.txt")
