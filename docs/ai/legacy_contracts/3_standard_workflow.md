## 3. Standard Workflow

1. Decompose the request once into ordered tasks in the first `thinking` message for that user request.
2. Query state with `query.model_summary`, `query.model_items`, or `query.selection` when ids or current context are needed.
3. If the intended CGCS task/module/tool path is genuinely uncertain, request user confirmation before running tools instead of guessing.
4. Resolve exact typed ids.
5. Execute the next required tool call with canonical JSON.
6. Read the tool result, then continue with the next item from the initial task list if it is still required and safe.
7. Fit/highlight the view only when useful.
8. Report object counts, ids, assumptions, and failures.
9. Run analysis/design/post-processing only when requested.
