# MCP server setup for collaborators

This repository uses three local stdio MCP servers. Each is a separate GitHub repository with its own `pyproject.toml`; this repository only pins and installs them.

| Server | Repository | Console commands | System dependency |
| --- | --- | --- | --- |
| Handoff | [Handoff_MCP](https://github.com/m053m716/Handoff_MCP) | `handoff-mcp`, `handoff-mcp-install` | None |
| GraphViz | [GraphViz_MCP](https://github.com/m053m716/GraphViz_MCP) | `graphviz-mcp`, `graphviz-mcp-vscode`, `graphviz-mcp-install` | Graphviz `dot` on `PATH` |
| LaTeX | [LaTeX_MCP](https://github.com/m053m716/LaTeX_MCP) | `latex-mcp`, `latex-mcp-vscode`, `latex-mcp-install` | TeX Live 2025 (Windows) or MacTeX (macOS) |

## Install with pip

Requires Python 3.11 or newer and Git on `PATH`. From the repository root:

```powershell
python -m venv .venv
.venv\Scripts\python.exe -m pip install -r tools/mcp/requirements.txt
```

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r tools/mcp/requirements.txt
```

The requirements file in [tools/mcp/requirements.txt](../tools/mcp/requirements.txt) installs each server from GitHub at a pinned commit, so every collaborator receives the same code. Installation produces the `handoff-mcp`, `graphviz-mcp`, and `latex-mcp` commands in `.venv/Scripts` (Windows) or `.venv/bin` (macOS/Linux).

## Install with the script

The script creates `.venv` when missing, installs the same requirements file, verifies the three commands, and warns when a system dependency is missing.

```powershell
pwsh tools/mcp/install-mcp.ps1
```

```bash
bash tools/mcp/install-mcp.sh
```

## Register the servers with the editor

Installation alone does not configure an editor. Registration writes the project-local client configuration (`.mcp.json`, `.codex/config.toml`, and `.vscode/mcp.json`) using each server's own registration command, which records the correct interpreter and server paths for the local machine. These generated files contain absolute machine-specific paths and must not be copied between machines.

```powershell
pwsh tools/mcp/install-mcp.ps1 -Register
```

```bash
bash tools/mcp/install-mcp.sh --register
```

Alternatively, register once per machine for every project:

```powershell
.venv\Scripts\handoff-mcp-install.exe
.venv\Scripts\graphviz-mcp-install.exe
.venv\Scripts\latex-mcp-install.exe
```

After registration, reload the editor window and confirm all three servers connect.

## System dependencies

pip installs only the Python servers. Install these separately:

- GraphViz: install Graphviz from https://graphviz.org/download/ and confirm `dot -V` succeeds.
- LaTeX: install TeX Live 2025 at `C:\texlive\2025` on Windows or MacTeX on macOS, following the LaTeX_MCP repository instructions.

Both servers report a missing system dependency at runtime, so installation can be verified before these are present.

## Updating the pins

Edit the commit hashes in [tools/mcp/requirements.txt](../tools/mcp/requirements.txt). Change the version comment to match the `version` in the upstream `pyproject.toml`. Verify the update in a clean virtual environment:

```powershell
python -m venv $env:TEMP\mcp-verify
$env:TEMP\mcp-verify\Scripts\python.exe -m pip install -r tools/mcp/requirements.txt
$env:TEMP\mcp-verify\Scripts\handoff-mcp.exe --version
```
