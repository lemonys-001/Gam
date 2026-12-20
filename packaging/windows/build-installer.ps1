# Build ariFS for Windows and produce dist\ariFS-Setup.exe (Inno Setup).
# Requires: CMake, a Visual Studio 2022 C++ toolchain, Inno Setup 6
# (install with: choco install innosetup -y).
$ErrorActionPreference = "Stop"
$Root = Resolve-Path "$PSScriptRoot\..\.."
Set-Location $Root

cmake -S . -B build\windows -A x64 -DCMAKE_BUILD_TYPE=Release
if ($LASTEXITCODE -ne 0) { throw "CMake configure failed" }
cmake --build build\windows --config Release -j
if ($LASTEXITCODE -ne 0) { throw "Build failed" }

& build\windows\Release\ariFS-simtest.exe
if ($LASTEXITCODE -ne 0) { throw "Simulation tests failed" }

$iscc = Get-Command ISCC.exe -ErrorAction SilentlyContinue
if (-not $iscc) {
    $cand = @("$env:ProgramFiles\Inno Setup 6\ISCC.exe", "${env:ProgramFiles(x86)}\Inno Setup 6\ISCC.exe") | Where-Object { Test-Path $_ } | Select-Object -First 1
    if ($cand) { $iscc = $cand }
}
if (-not $iscc) { throw "ISCC.exe not found. Install Inno Setup 6: choco install innosetup -y" }
& $iscc.Source packaging\windows\ariFS.iss
if ($LASTEXITCODE -ne 0) { throw "Inno Setup failed" }
Write-Host "Installer ready: dist\ariFS-Setup.exe"
