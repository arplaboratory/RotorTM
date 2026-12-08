param(
    [ValidateSet('Gui','Test','Replay')][string]$Action = 'Gui',
    [string]$MatlabExe,
    [switch]$WithRViz,
    [switch]$SpartanHandoff,
    [switch]$UseROS,
    [string]$HistoryFile
)
$ErrorActionPreference = 'Stop'
$repo = Split-Path $PSScriptRoot -Parent

if ($SpartanHandoff -and $Action -ne 'Gui') {
    throw '-SpartanHandoff requires -Action Gui.'
}
if ($WithRViz -and ($Action -ne 'Gui' -or $UseROS)) {
    throw '-WithRViz starts a ROS session for the GUI. Use it with -Action Gui and omit -UseROS.'
}
if (!$MatlabExe) {
    $command = Get-Command matlab.exe -ErrorAction SilentlyContinue
    $standardInstall = Join-Path $env:ProgramFiles 'MATLAB\R2025b\bin\matlab.exe'
    $registeredInstalls = foreach ($hive in 'HKCU','HKLM') {
        $key = "$($hive):\SOFTWARE\MathWorks\MATLAB\25.2"
        $install = (Get-ItemProperty -LiteralPath $key -ErrorAction SilentlyContinue).MATLABROOT
        if ($install) { Join-Path $install 'bin\matlab.exe' }
    }
    $candidates = @($command.Source) + @($registeredInstalls) + @($standardInstall)
    $MatlabExe = $candidates | Where-Object { $_ -and (Test-Path -LiteralPath $_ -PathType Leaf) } | Select-Object -First 1
    if (!$MatlabExe) { throw 'MATLAB R2025b was not found. Pass -MatlabExe with the full path to matlab.exe.' }
}
$MatlabExe = (Get-Item -LiteralPath $MatlabExe).FullName

$env:ROTORTM_MASTER_URI = $null
$env:ROTORTM_NODE_HOST = $null
$network = Join-Path $repo 'runtime\ros_network.env'
$session = $null
$rosProcess = $null
$repoForMatlab = $repo.Replace('\','/').Replace("'","''")
if ($Action -eq 'Test') {
    & (Join-Path $PSScriptRoot 'Setup-PolyFlyCasadi.ps1')
}

try {
    if ($WithRViz) {
        $wsl = Get-Command wsl.exe -ErrorAction SilentlyContinue
        if (!$wsl) { throw 'WSL is required for RViz. Complete the one-time ROS setup in the troubleshooting guide.' }
        $sessionId = [Guid]::NewGuid().ToString('N')
        $session = Join-Path $repo "runtime\ros_sessions\$sessionId"
        New-Item -ItemType Directory -Path $session -Force | Out-Null
        $network = Join-Path $session 'network.env'
        $rosLog = Join-Path $session 'ros.log'
        $rosError = Join-Path $session 'ros.err'
        Write-Host 'Starting ROS master and RViz in WSL...'
        $processOptions = @{
            FilePath = $wsl.Source
            WorkingDirectory = $repo
            WindowStyle = 'Hidden'
            ArgumentList = @('-d','Ubuntu-20.04','--','bash','tools/polyfly_ros.sh','session',$sessionId)
            RedirectStandardOutput = $rosLog
            RedirectStandardError = $rosError
        }
        $rosProcess = Start-Process @processOptions -PassThru
        $deadline = [DateTime]::UtcNow.AddSeconds(60)
        while (!(Test-Path -LiteralPath $network)) {
            if ($rosProcess.HasExited -or [DateTime]::UtcNow -ge $deadline) {
                $detail = Get-Content -LiteralPath $rosError -Tail 8 -ErrorAction SilentlyContinue
                $message = "ROS or RViz did not start. See $rosLog and $rosError."
                if ($detail) { $message += [Environment]::NewLine + ($detail -join [Environment]::NewLine) }
                throw $message
            }
            Start-Sleep -Milliseconds 250
        }
    }

    if ($WithRViz -or $UseROS -or $Action -eq 'Replay') {
        if (!(Test-Path -LiteralPath $network)) {
            throw 'ROS master configuration is missing. Start Start-PolyFlyROS.ps1 -Mode Master first.'
        }
        foreach ($line in Get-Content -LiteralPath $network) {
            if ($line -match '^ROS_MASTER_URI=(.+)$') { $env:ROTORTM_MASTER_URI = $Matches[1] }
            if ($line -match '^WINDOWS_NODE_HOST=(.+)$') { $env:ROTORTM_NODE_HOST = $Matches[1] }
        }
        if (!$env:ROTORTM_MASTER_URI -or !$env:ROTORTM_NODE_HOST) {
            throw 'ROS network configuration is incomplete. Restart the ROS launcher.'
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
        if (!$ready) { throw "Cannot reach the ROS master at $uri. Restart the ROS launcher." }
    }

    switch ($Action) {
        'Gui' {
            $startup = "workbench=run_rotortm_gui('polyfly');"
            if ($SpartanHandoff) { $startup = 'workbench=start_spartan_handoff;' }
            $matlabArgs = @('-desktop','-sd',$repo,'-r',$startup)
            if ($WithRViz) {
                Write-Host 'RViz is ready. Starting the MATLAB Workbench...'
                $matlabArgs = @('-wait') + $matlabArgs
            }
            & $MatlabExe @matlabArgs
        }
        'Test' {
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
    $exitCode = $LASTEXITCODE
} finally {
    if ($rosProcess) {
        [IO.File]::WriteAllText((Join-Path $session 'stop'), '')
        if (!$rosProcess.WaitForExit(12000)) {
            Write-Warning "The RViz session is still shutting down. See $rosLog."
        }
    }
}
exit $exitCode
