## 7. Failure Handling

- If a mutation fails and the returned message/data/schema makes the correction clear, retry with the canonical field names and typed ids from this document.
- If ids are missing or invalid, query model items and retry with exact typed ids.
- If selection is empty, ask the user to select objects or infer ids from `query.model_items`.
- If analysis fails because of missing loads, query load groups and create a new task with explicit `activeLoadGroupIds`.
- If analysis fails because of missing constraints or rigid body modes, inspect constraints and ask for support conditions if they cannot be inferred.
- If `post.show_result` fails, call `post.query_results` and choose an exact returned `previewKind`.
