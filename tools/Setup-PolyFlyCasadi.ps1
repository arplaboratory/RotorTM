$ErrorActionPreference = 'Stop'
$repo = Split-Path $PSScriptRoot -Parent
$dependency = Join-Path $repo 'runtime\casadi'
$package = 'casadi-3.7.2-windows64-matlab2018b'
$archive = Join-Path $dependency "$package.zip"
$destination = Join-Path $dependency $package
$hash = '62C14A93949D907E4354C2A30741CFE03A64935B9FD88B2F14EF18EDAFEFB28A'

if (Test-Path -LiteralPath (Join-Path $destination '+casadi\CasadiMeta.m')) { return }
New-Item -ItemType Directory -Path $dependency -Force | Out-Null
if (!(Test-Path -LiteralPath $archive) -or (Get-FileHash -LiteralPath $archive).Hash -ne $hash) {
    $download = "$archive.$PID.download"
    try {
        $ProgressPreference = 'SilentlyContinue'
        Invoke-WebRequest -UseBasicParsing -Uri "https://github.com/casadi/casadi/releases/download/3.7.2/$package.zip" -OutFile $download
        if ((Get-FileHash -LiteralPath $download).Hash -ne $hash) {
            throw 'CasADi download failed SHA-256 verification.'
        }
        Move-Item -LiteralPath $download -Destination $archive -Force
    } finally {
        if (Test-Path -LiteralPath $download) { Remove-Item -LiteralPath $download }
    }
}
Expand-Archive -LiteralPath $archive -DestinationPath $destination -Force
if (!(Test-Path -LiteralPath (Join-Path $destination '+casadi\CasadiMeta.m'))) {
    throw "CasADi extraction is incomplete under $destination."
}
