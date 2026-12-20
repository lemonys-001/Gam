# Build ariFS for Windows and produce dist\ariFS-Setup.exe (Inno Setup).
# Requires: CMake, a Visual Studio 2022 C++ toolchain, Inno Setup 6
# (install with: choco install innosetup -y).
$ErrorActionPreference = "Stop"
$Root = Resolve-Path "$PSScriptRoot\..\.."
Set-Location $Root

function Invoke-Checked([string]$What, [scriptblock]$Cmd) {
    & $Cmd
    if ($LASTEXITCODE -ne 0) { throw "$What failed (exit $LASTEXITCODE)" }
}
Invoke-Checked "CMake configure" { cmake -S . -B build\windows -A x64 -DCMAKE_BUILD_TYPE=Release }
Invoke-Checked "Build" { cmake --build build\windows --config Release -j }
& build\windows\Release\ariFS-simtest.exe
if ($LASTEXITCODE -ne 0) { throw "Simulation tests failed" }

$isccPath = $null
$cmd = Get-Command ISCC.exe -ErrorAction SilentlyContinue
if ($cmd) { $isccPath = $cmd.Source }
if (-not $isccPath) {
    $cand = @("$env:ProgramFiles\Inno Setup 6\ISCC.exe", "${env:ProgramFiles(x86)}\Inno Setup 6\ISCC.exe", "$env:ChocolateyInstall\bin\ISCC.exe") | Where-Object { $_ -and (Test-Path $_) } | Select-Object -First 1
    if ($cand) { $isccPath = $cand }
}
if (-not $isccPath) { throw "ISCC.exe not found. Install Inno Setup 6: choco install innosetup -y" }
& $isccPath packaging\windows\ariFS.iss
if ($LASTEXITCODE -ne 0) { throw "Inno Setup failed" }
Write-Host "Installer ready: dist\ariFS-Setup.exe"
