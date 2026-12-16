# 参与 CGCS / Contributing

- 复现问题时提供版本、工况、单位、预期和实际结果。请用删减后的原创算例，移除客户信息、工程路径与 AI 密钥。涉及安全或隐私的问题请参阅 [SECURITY.md](SECURITY.md)。
- 建议从 [源码导览](docs/SOURCE.md) 查找计算模块。与物理模型有关的变更请给出简短推导、边界条件、误差与对照算例。说明对收敛、能量和数值稳定性的影响。
- 每个拉取请求处理一个问题。附上构建环境、已执行的测试和仍待验证的行为。界面改动建议附截图。不要提交编译目录、本地凭据、未经许可的工程或商业软件。
- 阅读 [CGCS 条款](LICENSE.md) 和 [第三方声明](THIRD_PARTY_NOTICES.md)。仅提交有权提供、可按相应条款分发的材料。条款正式批准前暂缓合并外部贡献。

Please include a minimal shareable model, units, load case, version, expected outcome and actual result. For numerical changes, document the formulation, boundary conditions and regression checks. Keep each pull request focused. Explain limitations and do not include private information, generated binaries or materials you cannot redistribute under the applicable terms. See [Build and test](BUILDING.md).
