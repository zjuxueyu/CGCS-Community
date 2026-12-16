# CGCS 本地文档读取器

支持 XLSX（全部工作表，包括隐藏表）、DOCX 正文和表格、带文字层的 PDF。
只处理 CGCS 提供的临时快照，不跟随工作簿外部链接，不执行宏、公式或脚本。
每行附原始页码/工作表及行号，扫描页、加密文件、异常结构或超过资源上限会明确失败。
公式缓存保留为 `FORMULA=...; CACHED=...` 文本，不能静默作为模型参数。
PDF 的图形/图片和 DOCX 的图片不做 OCR，读取警告必须在导入核对中处理。

在开发环境安装 requirements.txt 后构建：

```powershell
python tools/import_reader/package.py
```

CMake 会把构建好的整个目录部署至程序旁 `tools/import-reader`。运行软件不需要系统 Python。
依赖使用 pypdf（BSD）和 defusedxml（PSF）；随发布包保留依赖许可。

回归：`python tests/ImportDocumentReaderTests.py`。
接口参考：[pypdf 文本提取](https://pypdf.readthedocs.io/en/stable/user/extract-text.html)、[Python ZIP 读取](https://docs.python.org/3/library/zipfile.html)。
