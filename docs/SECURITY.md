# 安全与隐私 · Security and privacy

启动时可能向 GitHub 查询最新正式版，每 24 小时最多自动请求一次。检查无需登录，不发送模型或 AI 凭据。在 **F1 → 检查更新** 中可关闭自动检查。下载和安装均需确认。安装文件的 SHA-256 来自 GitHub Releases，与发布账号共用信任来源。详见[更新说明](UPDATES.md)。

Automatic checks contact GitHub at most once per 24 hours, without sending projects or AI credentials. Disable them under **F1 → Check for updates**. Both download and installation require confirmation. The SHA-256 is provided by the same GitHub release that hosts the files.

请通过 [GitHub 私密报告](https://github.com/zjuxueyu/CGCS-Community/security/advisories/new) 提交版本、影响和最小复现步骤。入口未启用时，请联系维护者获取私密渠道。请勿在公开 Issue 中披露漏洞细节、密钥或客户工程。

从官方发布页下载并核对 `SHA256SUMS.txt`。仅打开可信工程。AI 可能向所选服务发送提示词、选区、模型和文件内容。敏感工程请关闭 AI 或使用获准的服务。

[Report vulnerabilities privately](https://github.com/zjuxueyu/CGCS-Community/security/advisories/new) or ask the maintainer for a private channel. Include the version, impact and reproduction steps. Verify downloads against `SHA256SUMS.txt`. Your AI provider may receive prompts, selections, model data and file contents. Use an approved service or turn AI off for sensitive work.
