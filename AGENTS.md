# AGENTS.md
Use a declarative register. Avoid aphorisms, coinage, and persuasive or dramatic literature.

<!-- handoff-mcp:begin (managed by `handoff-mcp init --vscode`) -->
## Handoff MCP — session memory for agents

This repo has the `handoff` MCP server configured (see `.mcp.json` /
`.codex/config.toml`). It is a durable, project-scoped place to leave
breadcrumbs between sessions. Use it instead of re-deriving context.

**At the start of a session**, call `handoff_list` to reload where prior work
stopped and what to do next, and `todo_list` for outstanding next steps. This is
cheaper and more reliable than re-reading the whole transcript.

**While working**, when you find something that must be done but is not the
current focus, call `todo_add` rather than holding it in the conversation.

**When context gets heavy** (stale greps, large logs, finished sub-tasks pile
up), call `context_report`, then `context_compact` — it returns a
summarise-then-handoff procedure and can persist the summary as a handoff in one
call.

**At the end of a work chunk**, call `handoff_add` with a summary, next steps,
and the few key facts (file paths, decisions, gotchas) the next worker needs. A
fresh session can then resume from `handoff_list` alone.

**Close the loop** with `todo_update` (done/dropped) and `handoff_resolve` so
the open lists stay a true worklist.

| Tool | Use it to |
| --- | --- |
| `handoff_list` | Reload breadcrumbs at session start. |
| `handoff_add` | Record where you stopped and what is next. |
| `handoff_resolve` | Mark a handoff done. |
| `todo_add` / `todo_list` / `todo_update` | Track next-step TODOs. |
| `project_status` | Counts of open todos and handoffs. |
| `context_report` / `context_compact` | Notice and shrink a bloated context window. |

Every tool is scoped to this project only; there is no way to reach another
project's data. Full reference: `docs/TOOL_GUIDE.md`.
<!-- handoff-mcp:end -->

<!-- graphviz-mcp:begin -->
# GraphViz diagrams

Use the GraphViz MCP tools for state machines, state-transition diagrams, flowcharts,
directed dependency graphs, and architecture/data-flow diagrams. Treat a version-controlled
`.dot` file as the source of truth and render SVG by default. Keep any single graph within
five rows, five columns, and 25 nodes, including boundary context. Author the complete
meaningful graph first; do not pre-split by coordinates or draw anonymous folder-to-folder
overviews. Small oversized layouts are reflowed into one image; larger graphs are grouped
by connectivity. Use labeled cluster subgraphs or node `mcp_group="Subsystem name"`
attributes to express semantic boundaries. Every detail panel should explain a relationship
with real node names, edge labels, and incoming/outgoing boundary endpoints. Inspect the
returned `artifacts` and `boundary_connections`; revise grouping when a panel is unhelpful.
Keep generated `.bounded.dot`, parent/inner `.dot` sources and images. Publish/sync embeds
detail panels in Markdown, since links inside embedded SVGs may not be clickable.
Do not create decorative diagrams or edit unrelated Markdown.

## Typical usage patterns

- **Author from scratch:** call `graphviz_render_source` with `project_dir`, the DOT
  `dot_source`, and a repository-relative `dot_path` (e.g. `docs/diagrams/state.dot`). The
  `.dot` source is kept beside the rendered artifact.
- **Re-render an existing source:** call `graphviz_render` with `project_dir` and `dot_path`
  after editing the `.dot` file; choose `format` (`svg`/`png`/`pdf`) and `engine` as needed.
- **Check before committing:** call `graphviz_validate` and inspect
  `layout.requires_bounded_layout` for reflow and `layout.requires_encapsulation` for splitting.
- **Publish into Markdown:** call `graphviz_publish_markdown` with the target `markdown_path`
  and an optional `anchor` (an exact heading or line) to insert/refresh one managed image
  block. Repeated calls update the block in place rather than duplicating it.
- **Refresh everything:** call `graphviz_sync` to re-render a source and, when `markdown_path`
  is supplied, refresh its managed Markdown block.
- **Inspect the environment:** call `graphviz_environment` (no arguments) to confirm the
  resolved `dot` path, version, engines, and enforced limits.
<!-- graphviz-mcp:end -->

<!-- latex-mcp:begin -->
## LaTeX MCP server

This repository is configured to use the local `latex` MCP server for
compiling and inspecting LaTeX. The server invokes the configured TeX Live
(Windows) or MacTeX (macOS) toolchain, never enables shell escape, and never
installs packages.

### Tools

- `latex_environment` — report the exact TeX binaries and versions. Call this
  first when a build behaves unexpectedly; Windows paths are under
  `C:\texlive\2025\bin\windows`, while macOS paths use
  `/Library/TeX/texbin`.
- `latex_find_file` — resolve a simple TeX filename (for example
  `IEEEtran.cls` or `siunitx.sty`) to distinguish a missing package from a
  source error.
- `latex_build` — build with pdfLaTeX/LatexMk. Pass an explicit absolute
  `project_dir` and the relative `main_tex`. Inspect the returned `errors`
  and `warnings`; the full log stays at `log_path`.
- `latex_clean` — remove only standard LatexMk-generated products.

### Preferred style

- For a new IEEEtran journal manuscript, start from the server resource
  `latex://templates/ieeetran-journal-preamble.tex`. Discover it with
  `resources/list` and fetch it with `resources/read`; extend it with
  manuscript-specific packages rather than rewriting an existing preamble.
- Do not retrofit an existing document onto the template merely because the
  resource exists. Let repository and venue requirements override it.
- Builds run with shell escape disabled. A warning to that effect is expected
  and confirms the intended policy; work that needs external shell commands
  needs a separately reviewed workflow.

### Typical request

> Use the latex MCP server to compile the manuscript in this workspace: find
> the main `.tex` file, build it, inspect any errors, fix them, and rebuild
> until the build succeeds.
<!-- latex-mcp:end -->
