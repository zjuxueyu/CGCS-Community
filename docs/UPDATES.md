# CGCS 版本更新 / Software updates

## 从 v0.12.0 升级

v0.12.0 没有内置检查入口，需要手动升级一次。开始前请保存工程。

- 使用 Windows 安装版的用户可双击 [v0.12.0 → v0.12.1 增量包](https://github.com/zjuxueyu/CGCS-Community/releases/download/v0.12.1/CGCS-Update-0.12.0-to-0.12.1.exe)。程序从当前用户的 v0.12.0 安装目录读取未变文件。
- 使用免安装版的用户可将[新版 ZIP](https://github.com/zjuxueyu/CGCS-Community/releases/download/v0.12.1/CGCS-portable.zip) 解压到新目录。也可以在命令提示符中运行以下命令，把示例路径替换为原 `cgcs.exe` 所在的文件夹。

```bat
CGCS-Update-0.12.0-to-0.12.1.exe --source-dir "D:\CGCS"
```

首次使用、从更早版本升级或原版文件校验失败时，请使用[完整安装包](https://github.com/zjuxueyu/CGCS-Community/releases/download/v0.12.1/CGCS_Setup.exe)或新版 ZIP。

## 在 CGCS 中检查版本

从 v0.12.1 起，按 **F1 → 检查更新** 或 **Ctrl+Alt+U** 查看最新正式版。首次启动检查默认开启，24 小时内最多自动检查一次，可在更新窗口中关闭。自动检查失败时不打断工作，手动检查可重试。选择「跳过此版本」仅关闭该版本的自动提醒。

检查时只读取 GitHub Releases 的公开信息，不上传工程、提示词或 AI 密钥。GitHub 会收到请求的常规网络信息。离线时仍可使用本地建模和计算功能。

如果发布页提供匹配当前版本的增量包，CGCS 会优先选择它，否则提供完整安装包。确认下载后，CGCS 会在下载目录中创建独立文件夹，比对下载大小和 GitHub 返回的 SHA-256。校验通过后点击「启动安装」，安装器还会要求确认目标目录。请从官方渠道获取文件，保留原版直至核对完工程结果。

增量包只包含新增和变更文件。安装器在临时目录中组装新版本，逐个核对文件后才将它移入新目录。安装版按版本分别注册，免安装版在原目录旁生成 `CGCS-新版本号`。旧版和个人工程保留，原目录内自建文件不会自动复制。如需回到旧版，请直接运行原来的 `cgcs.exe`。

## English

Save your work before upgrading. **v0.12.0 requires one manual upgrade.** For a standard installation, run the [incremental installer](https://github.com/zjuxueyu/CGCS-Community/releases/download/v0.12.1/CGCS-Update-0.12.0-to-0.12.1.exe). For a portable copy, extract the new ZIP to a fresh folder or run the command above with the original application directory. For earlier or modified installations, use the full installer or ZIP.

Starting with v0.12.1, use **F1 → Check for updates** or **Ctrl+Alt+U**. You can disable automatic startup checks or skip a release. Automatic checks run at most once every 24 hours. CGCS reads public metadata from GitHub without submitting projects or API credentials. Local analysis works offline.

The dialog offers a matching incremental installer when available, otherwise a full installer. Downloads and setup require confirmation. CGCS checks the file size and SHA-256 before launch. Setup verifies the reconstructed files in a staging directory and keeps your prior installation. Launch the previous executable to return to it. Personal files remain in their original location.
