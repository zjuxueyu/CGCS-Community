"""Stage the independent Gmsh program. Do not load a Gmsh DLL into CGCS."""
from pathlib import Path
import argparse
import hashlib
import http.client
import urllib.error
import urllib.request
import zipfile
import shutil
import time

ROOT = Path(__file__).resolve().parents[1]
NAME = "gmsh-4.15.2-Windows64"
SOURCE = "gmsh-4.15.2-source.tgz"
DIGESTS = {
    "bin/Windows/" + NAME + ".zip": "a8208b56aedee3434907a893e303422acacd9003140766e09f2abbc664ba7157",
    "src/" + SOURCE: "be3f66f225d27ba9fa014f07e83169285da8a051b0e8ab7103d88066b39bdd3e",
}
EXE_SHA = "317c43391e5b1fab3a1dd80dc5245dad6e2d087910f4b8ebc234bd6d4b8f41a1"


def fetch(path, cache):
    target = cache / Path(path).name
    if target.exists():
        if hashlib.sha256(target.read_bytes()).hexdigest() != DIGESTS[path]:
            raise ValueError("Check cached file: " + str(target))
        return target
    part = target.with_suffix(target.suffix + ".part")
    for attempt in range(3):
        offset = part.stat().st_size if part.exists() else 0
        headers = {"Range": f"bytes={offset}-"} if offset else {}
        request = urllib.request.Request("https://gmsh.info/" + path, headers=headers)
        print(f"Downloading {target.name} from gmsh.info (try {attempt + 1}/3)", flush=True)
        try:
            with urllib.request.urlopen(request, timeout=90) as response:
                resume = response.status == 206
                if resume and not response.headers.get("Content-Range", "").startswith(f"bytes {offset}-"):
                    raise ValueError("Incorrect download range for " + target.name)
                if not resume:
                    offset = 0
                size = int(response.headers.get("Content-Length", 0))
                with part.open("ab" if resume else "wb") as output:
                    while chunk := response.read(1024 * 1024):
                        output.write(chunk)
                        print(f"  {target.name}  {output.tell() / 1048576:.1f} MiB", flush=True)
                    if size and output.tell() != size + offset:
                        raise OSError("Incomplete download")
            if hashlib.sha256(part.read_bytes()).hexdigest() != DIGESTS[path]:
                part.unlink()
                raise ValueError("Unexpected Gmsh download: " + target.name)
            part.replace(target)
            return target
        except (OSError, http.client.IncompleteRead) as error:
            if isinstance(error, urllib.error.HTTPError) and error.code == 416:
                part.unlink(missing_ok=True)
            if attempt == 2:
                raise
            time.sleep(3)


def prepare(cache, dest, dist):
    cache.mkdir(parents=True, exist_ok=True)
    archive, source = (fetch(path, cache) for path in DIGESTS)
    dest.mkdir(parents=True, exist_ok=True)
    dist.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(archive) as z:
        for name in ("gmsh.exe", "LICENSE.txt", "CREDITS.txt", "README.txt", "CHANGELOG.txt"):
            (dest / name).write_bytes(z.read(NAME + "/" + name))
    if hashlib.sha256((dest / "gmsh.exe").read_bytes()).hexdigest() != EXE_SHA:
        raise ValueError("Unexpected Gmsh executable")
    if source.resolve() != (dist / SOURCE).resolve():
        shutil.copyfile(source, dist / SOURCE)
    print("Verified Gmsh 4.15.2 CLI and matching source archive")


if __name__ == "__main__":
    arg = argparse.ArgumentParser()
    arg.add_argument("--cache", type=Path, default=ROOT / "build/downloads")
    arg.add_argument("--dest", type=Path, default=ROOT / "build/Release/tools/gmsh")
    arg.add_argument("--dist", type=Path, default=ROOT / "dist")
    args = arg.parse_args()
    prepare(args.cache, args.dest, args.dist)
