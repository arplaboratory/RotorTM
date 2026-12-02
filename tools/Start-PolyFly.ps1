param(
    [ValidateSet('Gui','Test','Replay')][string]$Action = 'Gui',
    [string]$MatlabExe,
    [switch]$UseROS,
    [string]$HistoryFile
)
$ErrorActionPreference = 'Stop'
$repo = Split-Path $PSScriptRoot -Parent
if (!$MatlabExe) {
    $command = Get-Command matlab.exe -ErrorAction SilentlyContinue
    $standardInstall = Join-Path $env:ProgramFiles 'MATLAB\R2025b\bin\matlab.exe'
    if ($command) { $MatlabExe = $command.Source }
    elseif (Test-Path -LiteralPath $standardInstall) { $MatlabExe = $standardInstall }
    else { throw 'MATLAB R2025b was not found. Pass -MatlabExe with the full path to matlab.exe.' }
}
$MatlabExe = (Get-Item -LiteralPath $MatlabExe).FullName

$env:ROTORTM_MASTER_URI = $null
$env:ROTORTM_NODE_HOST = $null
if ($UseROS -or $Action -eq 'Replay') {
    $network = Join-Path $repo 'runtime\ros_network.env'
    if (!(Test-Path -LiteralPath $network)) {
        throw 'ROS master configuration is missing. Start Start-PolyFlyROS.ps1 -Mode Master first.'
    }
    foreach ($line in Get-Content -LiteralPath $network) {
        if ($line -match '^ROS_MASTER_URI=(.+)$') { $env:ROTORTM_MASTER_URI = $Matches[1] }
        if ($line -match '^WINDOWS_NODE_HOST=(.+)$') { $env:ROTORTM_NODE_HOST = $Matches[1] }
    }
    if (!$env:ROTORTM_MASTER_URI -or !$env:ROTORTM_NODE_HOST) {
        throw 'ROS network configuration is incomplete. Restart Start-PolyFlyROS.ps1 -Mode Master.'
    }
    $uri = [Uri]$env:ROTORTM_MASTER_URI
    $client = [Net.Sockets.TcpClient]::new()
    try {
        $ready = $client.ConnectAsync($uri.Host, $uri.Port).Wait(2000) -and $client.Connected
    } catch {
        $ready = $false
    } finally {
        $client.Dispose()
    }
    if (!$ready) { throw "Cannot reach the ROS master at $uri. Start or restart the Master terminal." }
}

$repoForMatlab = $repo.Replace('\','/').Replace("'","''")
switch ($Action) {
    'Gui' {
        & (Join-Path $PSScriptRoot 'Setup-PolyFlyCasadi.ps1')
        & $MatlabExe -desktop -sd $repo -r "workbench=run_rotortm_gui('polyfly');"
    }
    'Test' {
        & (Join-Path $PSScriptRoot 'Setup-PolyFlyCasadi.ps1')
        & $MatlabExe -wait -sd $repo -batch "addpath(fullfile('$repoForMatlab','tests')); verify_polyfly;"
    }
    'Replay' {
        if (!$HistoryFile -or !(Test-Path -LiteralPath $HistoryFile -PathType Leaf)) {
            throw 'Pass -HistoryFile with the path to a point-mass simulation history.mat.'
        }
        $historyForMatlab = (Get-Item -LiteralPath $HistoryFile).FullName.Replace('\','/').Replace("'","''")
        & $MatlabExe -wait -sd $repo -batch "rotortm_add_paths; replay_polyfly('$historyForMatlab');"
    }
}
exit $LASTEXITCODE
