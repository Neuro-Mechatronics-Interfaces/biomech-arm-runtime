# Install the Handoff / GraphViz / LaTeX MCP servers into the project venv.
# Usage (from anywhere):  pwsh tools/mcp/install-mcp.ps1 [-Register]
#   -Register  also write the project-local MCP client configs (.mcp.json,
#              .codex/config.toml, .vscode/mcp.json) via each server's own
#              registration command. Without it, only installation is done.
[CmdletBinding()]
param([switch]$Register)

$ErrorActionPreference = 'Stop'
$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$Venv = Join-Path $RepoRoot '.venv'
$Py = Join-Path $Venv 'Scripts\python.exe'

if (-not (Test-Path $Py)) {
    Write-Host "Creating project venv at $Venv"
    python -m venv $Venv
}
& $Py -m pip install --upgrade pip
& $Py -m pip install -r (Join-Path $PSScriptRoot 'requirements.txt')

$Scripts = Join-Path $Venv 'Scripts'
foreach ($cmd in 'handoff-mcp', 'graphviz-mcp', 'latex-mcp') {
    if (Test-Path (Join-Path $Scripts "$cmd.exe")) {
        Write-Host "OK  $cmd"
    } else {
        throw "Install did not produce $cmd.exe in $Scripts"
    }
}

# System dependencies pip cannot install (warn only; servers report at runtime).
if (Get-Command dot -ErrorAction SilentlyContinue) {
    Write-Host "OK  Graphviz 'dot' found: $((Get-Command dot).Source)"
} else {
    Write-Warning "Graphviz 'dot' not on PATH. Install Graphviz (https://graphviz.org/download/) for the GraphViz MCP server."
}
if (Test-Path 'C:\texlive\2025\bin\windows\latexmk.exe') {
    Write-Host 'OK  TeX Live 2025 found at C:\texlive\2025'
} else {
    Write-Warning 'TeX Live 2025 not found at C:\texlive\2025. Install it for the LaTeX MCP server (see docs/mcp_setup.md).'
}

if ($Register) {
    & (Join-Path $Scripts 'handoff-mcp.exe') init --vscode --path $RepoRoot
    & (Join-Path $Scripts 'graphviz-mcp-vscode.exe') $RepoRoot
    & (Join-Path $Scripts 'latex-mcp-vscode.exe') $RepoRoot
    Write-Host 'Wrote project-local MCP configs. Reload the editor window to connect.'
} else {
    Write-Host ''
    Write-Host 'Next: register the servers for this repo (writes .mcp.json / .codex/config.toml):'
    Write-Host '  tools\mcp\install-mcp.ps1 -Register'
    Write-Host 'or register globally once per machine:'
    Write-Host "  $Scripts\handoff-mcp-install.exe"
    Write-Host "  $Scripts\graphviz-mcp-install.exe"
    Write-Host "  $Scripts\latex-mcp-install.exe"
}
