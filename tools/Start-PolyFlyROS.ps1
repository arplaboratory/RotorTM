param(
    [ValidateSet('Setup','Master','RViz')][string]$Mode = 'Master',
    [string]$Distribution = 'Ubuntu-20.04'
)
$ErrorActionPreference = 'Stop'
$exitCode = 1
Push-Location -LiteralPath (Split-Path $PSScriptRoot -Parent)
try {
    & wsl.exe -d $Distribution -- bash tools/polyfly_ros.sh $Mode.ToLowerInvariant()
    $exitCode = $LASTEXITCODE
} finally {
    Pop-Location
}
if ($exitCode -ne 0) {
    Write-Error "ROS $Mode failed for WSL distribution '$Distribution' (exit code $exitCode). See the troubleshooting guide."
}
exit $exitCode
