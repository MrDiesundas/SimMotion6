$ErrorActionPreference = "Stop"

$source = Join-Path $PSScriptRoot "msfs2024_to_xplane_udp.py"
$distPath = Join-Path $PSScriptRoot "dist"
$workPath = Join-Path $PSScriptRoot "build"
$python = (Get-Command python -ErrorAction Stop).Source

Push-Location $PSScriptRoot
try {
    & $python -m PyInstaller `
        --noconfirm `
        --clean `
        --onedir `
        --console `
        --name "SimMotion5-MSFS-Bridge-Standby" `
        --paths $PSScriptRoot `
        --collect-all SimConnect `
        --distpath $distPath `
        --workpath $workPath `
        --specpath $PSScriptRoot `
        $source

    if ($LASTEXITCODE -ne 0) {
        throw "PyInstaller failed with exit code $LASTEXITCODE"
    }
}
finally {
    Pop-Location
}

Write-Output "Built: $(Join-Path $distPath 'SimMotion5-MSFS-Bridge-Standby\SimMotion5-MSFS-Bridge-Standby.exe')"
