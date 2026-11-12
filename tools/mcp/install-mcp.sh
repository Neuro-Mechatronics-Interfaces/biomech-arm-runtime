#!/usr/bin/env bash
# Install the Handoff / GraphViz / LaTeX MCP servers into the project venv.
# Usage:  tools/mcp/install-mcp.sh [--register]
#   --register  also write the project-local MCP client configs (.mcp.json,
#               .codex/config.toml, .vscode/mcp.json) via each server's own
#               registration command. Without it, only installation is done.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
VENV="$REPO_ROOT/.venv"
PY="$VENV/bin/python"

if [ ! -x "$PY" ]; then
    echo "Creating project venv at $VENV"
    python3 -m venv "$VENV"
fi
"$PY" -m pip install --upgrade pip
"$PY" -m pip install -r "$(dirname "${BASH_SOURCE[0]}")/requirements.txt"

for cmd in handoff-mcp graphviz-mcp latex-mcp; do
    if [ -x "$VENV/bin/$cmd" ]; then
        echo "OK  $cmd"
    else
        echo "Install did not produce $cmd in $VENV/bin" >&2
        exit 1
    fi
done

# System dependencies pip cannot install (warn only; servers report at runtime).
if command -v dot >/dev/null 2>&1; then
    echo "OK  Graphviz 'dot' found: $(command -v dot)"
else
    echo "WARNING: Graphviz 'dot' not on PATH. Install Graphviz (https://graphviz.org/download/) for the GraphViz MCP server." >&2
fi
if [ -x /Library/TeX/texbin/latexmk ] || command -v latexmk >/dev/null 2>&1; then
    echo "OK  TeX (latexmk) found"
else
    echo "WARNING: No TeX installation found. Install MacTeX (macOS) or TeX Live (see docs/mcp_setup.md) for the LaTeX MCP server." >&2
fi

if [ "${1:-}" = "--register" ]; then
    "$VENV/bin/handoff-mcp" init --vscode --path "$REPO_ROOT"
    "$VENV/bin/graphviz-mcp-vscode" "$REPO_ROOT"
    "$VENV/bin/latex-mcp-vscode" "$REPO_ROOT"
    echo "Wrote project-local MCP configs. Reload the editor window to connect."
else
    echo ""
    echo "Next: register the servers for this repo (writes .mcp.json / .codex/config.toml):"
    echo "  tools/mcp/install-mcp.sh --register"
    echo "or register globally once per machine:"
    echo "  $VENV/bin/handoff-mcp-install"
    echo "  $VENV/bin/graphviz-mcp-install"
    echo "  $VENV/bin/latex-mcp-install"
fi
