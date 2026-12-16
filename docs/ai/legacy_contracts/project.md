### Project

工程仅保存为 .cgcs。project.open 兼容旧 TXT/JSON，也打开 MGT/IGES/ANSYS APDL（成为只含结构模型的新工程）；保存旧格式时，project.save 必须提供新的 .cgcs 路径。TXT 使用 project.export_model，只导出模型，不保存设计/分析任务，不改变当前工程路径或已保存状态。

```json
{"tool": "project.open", "parameters": {"path": "D:/model.cgcs"}}
```

```json
{"tool": "project.save", "parameters": {"path": "D:/model.cgcs"}}
```

```json
{"tool": "project.import_model", "parameters": {"path": "D:/model.mgt"}}
```

```json
{"tool": "project.export_model", "parameters": {"path": "D:/model.cgcs"}}
```
