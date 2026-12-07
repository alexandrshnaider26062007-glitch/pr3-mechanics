param(
    [string] $SFMLDir,
    [switch] $TestOnly,
    [switch] $Capture
)
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $PSScriptRoot
$prCmake = Get-Command cmake.exe -ErrorAction SilentlyContinue
$prVsWhere = Join-Path ([Environment]::GetFolderPath('ProgramFilesX86')) 'Microsoft Visual Studio\Installer\vswhere.exe'
$prVs = if (Test-Path -LiteralPath $prVsWhere) {
    & $prVsWhere -latest -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
}
if ($prCmake) {
    $prCmakePath = $prCmake.Source
} elseif ($prVs) {
    $prCmakePath = Join-Path $prVs 'Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe'
}
if (!$prCmakePath -or !(Test-Path -LiteralPath $prCmakePath)) {
    throw 'CMake 3.28+ not found. Enable C++ CMake tools for Windows in Visual Studio Installer.'
}
$prBuild = if ($TestOnly) { 'build-verify' } else { 'build' }
$prArgs = @('-S', '.', '-B', $prBuild, '-A', 'x64')
$prHelp = & $prCmakePath --help | Out-String
if ($prHelp -match 'Visual Studio 18 2026' -and (Test-Path -LiteralPath $prVsWhere) -and
    (& $prVsWhere -latest -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationVersion) -match '^18\.') {
    $prArgs += @('-G', 'Visual Studio 18 2026')
} else {
    $prArgs += @('-G', 'Visual Studio 17 2022')
}
if ($TestOnly) { $prArgs += '-DPR3_GUI=OFF' } else { $prArgs += '-DPR3_GUI=ON' }
if ($SFMLDir) { $prArgs += "-DSFML_DIR=$SFMLDir" }
& $prCmakePath @prArgs
if ($LASTEXITCODE) { exit $LASTEXITCODE }
& $prCmakePath --build $prBuild --config Release
if ($LASTEXITCODE) { exit $LASTEXITCODE }
& ".\$prBuild\Release\pr3_verify.exe"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
if ($Capture -and !$TestOnly) {
    & ".\$prBuild\Release\pr3_sim.exe" --capture
    if ($LASTEXITCODE) { exit $LASTEXITCODE }
    python .\make_demo.py
    exit $LASTEXITCODE
}
