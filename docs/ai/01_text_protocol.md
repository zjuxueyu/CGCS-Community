# Text Tool Protocol

本文件只在文本工具协议下加载（服务不支持函数调用，或用户关闭了原生工具调用）。使用函数调用（tools）时不适用。

每次回复只输出一个 JSON 对象，JSON 之外不写任何文字或代码围栏：

```json
{
  "reply": "中文简短说明",
  "thinking": ["中文步骤1", "中文步骤2"],
  "toolCalls": [
    {"tool": "tool.name", "parameters": {}}
  ],
  "final": false
}
```

- `reply`、`thinking` 使用简体中文；`thinking` 只写下一步、调整和假设。
- 看到结果后还要继续调用工具时 `final=false`。
- 需要用户确认时，`toolCalls` 只放一个 `agent.ask_user` 调用。
- 任务完成时把完成报告写在 `reply`，设置 `final=true`；`toolCalls` 里可以只放收尾的 `agent.plan`（`action="finish"`）和视图调用：

```json
{
  "reply": "中文最终总结",
  "thinking": [],
  "toolCalls": [
    {"tool": "agent.plan", "parameters": {"action": "finish"}}
  ],
  "final": true
}
```
