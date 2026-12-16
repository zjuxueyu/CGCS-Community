"""Bounded, offline document extraction. Never executes macros or formulas.

The application supplies a private snapshot path and an output path. Original
page/sheet/cell locations accompany every extracted line. No network access.
"""
import csv
import io
import json
import pathlib
import posixpath
import re
import sys
import zipfile
from defusedxml import ElementTree as ET

MAX_BYTES = 100 * 1024 * 1024
MAX_LINES = 500000
S = "{http://schemas.openxmlformats.org/spreadsheetml/2006/main}"
W = "{http://schemas.openxmlformats.org/wordprocessingml/2006/main}"
R = "{http://schemas.openxmlformats.org/officeDocument/2006/relationships}"


class Output:
    def __init__(self):
        self.lines, self.locations, self.warnings = [], [], []
        self.size = 0

    def add(self, text, location):
        # Embedded newlines in cells stay escaped inside quoted TSV fields.
        self.size += len(text.encode("utf-8")) + len(location.encode("utf-8"))
        if self.size > MAX_BYTES or len(self.lines) >= MAX_LINES:
            raise ValueError("转换后的资料超过读取器上限，未截断或丢弃尾部数据。")
        self.lines.append(text)
        self.locations.append(location)

    def table_row(self, values, location):
        stream = io.StringIO()
        csv.writer(stream, delimiter="\t", lineterminator="").writerow(
            str(v).replace("\r", "\\r").replace("\n", "\\n") for v in values)
        self.add(stream.getvalue(), location)


def xml(archive, name):
    return ET.fromstring(archive.read(name))


def zip_reader(path, out):
    with zipfile.ZipFile(path) as archive:
        entries = archive.infolist()
        if len(entries) > 10000 or sum(x.file_size for x in entries) > MAX_BYTES:
            raise ValueError("Office 文件展开后超过上限。")
        names = {x.filename for x in entries}
        if len(names) != len(entries):
            raise ValueError("Office 容器包含重复文件名，无法可靠读取。")
        if any(x.flag_bits & 1 for x in entries):
            raise ValueError("不支持加密 Office 容器。")
        if "xl/workbook.xml" in names:
            shared = []
            if "xl/sharedStrings.xml" in names:
                for si in xml(archive, "xl/sharedStrings.xml").findall(S + "si"):
                    shared.append("".join(t.text or "" for t in si.iter(S + "t")))
            relations = {}
            for rel in xml(archive, "xl/_rels/workbook.xml.rels"):
                if rel.attrib.get("TargetMode") != "External":
                    target = rel.attrib["Target"]
                    target = posixpath.normpath(target.lstrip("/") if target.startswith("/") else "xl/" + target)
                    if not target.startswith("xl/"):
                        raise ValueError("工作表引用超出工作簿。")
                    relations[rel.attrib["Id"]] = target
            for sheet in xml(archive, "xl/workbook.xml").findall(S + "sheets/" + S + "sheet"):
                name = sheet.attrib["name"]
                out.add("# SHEET " + name + " | TSV; column 1 = original row number", "工作表 " + name)
                target = relations.get(sheet.attrib[R + "id"])
                if not target or target not in names:
                    raise ValueError("工作表缺失或为外部引用。")
                root = xml(archive, target)
                if root.find(S + "mergeCells") is not None:
                    out.warnings.append(f"工作表 {name} 含合并单元格，仅保留左上角存储值，不自动填充。")
                seen_rows = set()
                for row in root.findall(S + "sheetData/" + S + "row"):
                    rn = row.attrib.get("r", "")
                    if not re.fullmatch(r"[1-9][0-9]*", rn) or int(rn) > 1048576 or rn in seen_rows:
                        raise ValueError("工作表行号异常或重复。")
                    seen_rows.add(rn)
                    values = {}
                    for cell in row.findall(S + "c"):
                        coordinate = cell.attrib.get("r", "")
                        match = re.fullmatch(r"([A-Z]+)([1-9][0-9]*)", coordinate)
                        if not match or match[2] != rn:
                            raise ValueError("缺少可靠的单元格地址。")
                        col = 0
                        for letter in match[1]:
                            col = col * 26 + ord(letter) - 64
                        if col > 16384 or col in values:
                            raise ValueError("工作表列号异常或单元格重复。")
                        value = cell.findtext(S + "v")
                        kind = cell.attrib.get("t", "n")
                        if cell.find(S + "f") is not None:
                            # Cached formulas can be stale. Preserve the formula,
                            # do not silently feed the cached number to modelling.
                            value = "FORMULA=" + (cell.findtext(S + "f") or "") + "; CACHED=" + (value or "UNAVAILABLE")
                            if "公式未执行，缓存结果须确认。" not in out.warnings:
                                out.warnings.append("公式未执行，缓存结果须确认。")
                        elif kind == "s":
                            if not value or not value.isdecimal() or int(value) >= len(shared):
                                raise ValueError("共享文本索引无效。")
                            value = shared[int(value)]
                        elif kind == "inlineStr":
                            value = "".join(t.text or "" for t in cell.iter(S + "t"))
                        elif kind == "e":
                            raise ValueError(f"{name}!{coordinate} 含 Excel 错误值。")
                        values[col] = value or ""
                    if values:
                        out.table_row([rn] + [values.get(i, "") for i in range(1, max(values) + 1)], f"{name}!第 {rn} 行（从 A 列起）")
            return "xlsx"
        if "word/document.xml" in names:
            root = xml(archive, "word/document.xml")
            body = root.find(W + "body")
            if body is None:
                raise ValueError("Word 正文不存在。")
            def text(node):
                return "".join(t.text or "" for t in node.iter(W + "t"))
            for number, node in enumerate(body, 1):
                if node.tag == W + "p":
                    out.add(text(node), f"Word 正文段 {number}")
                elif node.tag == W + "tbl":
                    out.add("# TABLE " + str(number), f"Word 表 {number}")
                    for rn, row in enumerate(node.findall(W + "tr"), 1):
                        out.table_row([text(cell) for cell in row.findall(W + "tc")], f"Word 表 {number} 第 {rn} 行")
            if any("/media/" in n for n in names):
                out.warnings.append("Word 含图片，图片中的文字或几何未识别。")
            if any(re.fullmatch(r"word/(?:header\d+|footer\d+|footnotes|endnotes|comments)\.xml", n) for n in names):
                out.warnings.append("Word 含页眉、页脚、脚注、尾注或批注；当前仅提取正文与表格，这些附属内容需核对。")
            if root.find(".//" + W + "sdt") is not None or root.find(".//" + W + "ins") is not None or root.find(".//" + W + "del") is not None:
                out.warnings.append("Word 含内容控件或修订记录，正文提取可能不含其中全部内容，需核对原文。")
            if root.find(".//" + W + "altChunk") is not None:
                raise ValueError("Word 含未展开的嵌入正文，请另存为文本。")
            return "docx"
        raise ValueError("不支持此 ZIP/私有 Office 格式，请提供文本或 XLSX/DOCX 导出。")


def extract(path):
    out = Output()
    with open(path, "rb") as stream:
        signature = stream.read(8)
    if signature.startswith(b"PK\x03\x04"):
        kind = zip_reader(path, out)
    elif signature.startswith(b"%PDF-"):
        from pypdf import PdfReader
        reader = PdfReader(path)
        if reader.is_encrypted:
            raise ValueError("PDF 已加密，请提供未加密副本。")
        if len(reader.pages) > 2000:
            raise ValueError("PDF 页数超过 2000。")
        for number, page in enumerate(reader.pages, 1):
            content = page.get_contents()
            if content is None:
                raise ValueError(f"PDF 第 {number} 页没有可提取文字，可能是扫描页或空页，需核对原文。")
            if content and len(content.get_data()) > 8 * 1024 * 1024:
                raise ValueError(f"PDF 第 {number} 页内容流过大。")
            text = page.extract_text(extraction_mode="layout", layout_mode_strip_rotated=False)
            if not text or not text.strip():
                raise ValueError(f"PDF 第 {number} 页没有可提取文字，可能是扫描页，需 OCR 或文本导出。")
            out.add("# PDF PAGE " + str(number), f"PDF 第 {number} 页")
            for line, value in enumerate(text.splitlines(), 1):
                out.add(value, f"PDF 第 {number} 页文本行 {line}")
        out.warnings.append("PDF 按页面文字布局提取；图形、图片和复杂表格关系需核对原页。")
        kind = "pdf"
    else:
        raise ValueError("不支持的文档容器。")
    if not any(x.strip() and not x.startswith("#") for x in out.lines):
        raise ValueError("未提取到正文或表格数据。")
    return {"ok": True, "format": kind, "lines": out.lines, "locations": out.locations, "warnings": out.warnings}


def main():
    try:
        source, output = map(pathlib.Path, sys.argv[1:3])
        if source.stat().st_size > MAX_BYTES:
            raise ValueError("文档超过读取器大小上限。")
        result = extract(source)
    except Exception as exc:
        result = {"ok": False, "error": str(exc)[:1000]}
    output.write_text(json.dumps(result, ensure_ascii=False), encoding="utf-8")
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
