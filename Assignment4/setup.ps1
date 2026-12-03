param(
    [switch]$SkipVenv,
    [string]$Python = "python"
)

$ErrorActionPreference = "Stop"

Write-Host "Creating the Assignment 4 Python environment. No radio or motors will be accessed." -ForegroundColor Cyan

if (-not $SkipVenv) {
    if (-not (Test-Path ".venv")) {
        & $Python -m venv .venv
    }
    $pythonExe = Resolve-Path ".venv\Scripts\python.exe"
} else {
    $pythonExe = (Get-Command $Python).Source
}

& $pythonExe -m pip install --upgrade pip
& $pythonExe -m pip install -r requirements.txt

Write-Host "Offline setup complete." -ForegroundColor Green
Write-Host "Next: python main.py --mode dry-run --config config.example.json"
