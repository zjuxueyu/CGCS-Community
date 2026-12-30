"""Rebuild the static media index and make a portable HTML from this folder."""
import base64
import json
import re
import sys
import zipfile
from pathlib import Path

import impact_data

root = Path(__file__).resolve().parent
assets = sorted(
    f for folder in ("media", "projects")
    for f in (root / folder).iterdir() if f.is_file()
    and f.suffix in (".jpg", ".png", ".webp", ".vtt", ".mp4", ".csv", ".cgcs")
)


def read(name):
    return (root / name).read_text(encoding="utf-8")


def embed(f):
    mime = {
        ".jpg": "image/jpeg",
        ".png": "image/png",
        ".webp": "image/webp",
        ".svg": "image/svg+xml",
        ".vtt": "text/vtt;charset=utf-8",
        ".mp4": "video/mp4",
        ".csv": "text/csv;charset=utf-8",
    }.get(f.suffix, "application/octet-stream")
    return "data:" + mime + ";base64," + base64.b64encode(f.read_bytes()).decode("ascii")


def registry(offline):
    urls = {
        f.name: embed(f) if offline or f.suffix == ".vtt" else f.relative_to(root).as_posix()
        for f in assets
    }
    return "const assets=" + json.dumps(urls, separators=(",", ":")) + ";"


def build():
    impact_data.build()
    projects = ("art", "both", "drop", "findforce", "frame", "hall", "hallScene",
                "park", "raise10", "tune", "umbrella", "Drop-510_200")
    archive = root / "CGCS-Projects.zip"
    with zipfile.ZipFile(archive, "w") as z:
        for key in projects:
            data = (root / "projects" / (key + ".cgcs")).read_bytes()
            z.writestr(zipfile.ZipInfo("CGCS-Projects/" + key + ".cgcs"), data,
                       compress_type=zipfile.ZIP_DEFLATED)
    (root / "media.js").write_text(registry(False), encoding="utf-8")
    html = read("index.html").replace("mark.svg", embed(root / "mark.svg"))
    html = html.replace('href="CGCS-Projects.zip"', 'href="' + embed(archive) + '"')
    for css in re.findall(r'<link rel="stylesheet" href="(.*?)">', html):
        html = html.replace(
            f'<link rel="stylesheet" href="{css}">', "<style>" + read(css) + "</style>"
        )
    scripts = re.findall(r'<script src="(.*?)"></script>', html)
    for name in sorted(scripts, key=lambda k: k == "media.js"):
        src = registry(True) if name == "media.js" else read(name)
        if "</script" in src:
            raise ValueError("Inline script delimiter in " + name)
        html = html.replace(
            f'<script src="{name}"></script>', "<script>\n" + src + "\n</script>"
        )
    target = Path(sys.argv[1]) if len(sys.argv) > 1 else root.parent / "CGCS-offline.html"
    if target.resolve() == (root / "index.html").resolve():
        raise ValueError("Choose a separate file for the offline copy.")
    target.write_text(html, encoding="utf-8")
    print(target, target.stat().st_size)


if __name__ == "__main__":
    build()
