[CmdletBinding()]
param([int]$Port = 18800)
$ErrorActionPreference = 'Stop'
$taskRoot = $PSScriptRoot
$taskSsh = (Get-Command ssh.exe -CommandType Application).Source
$taskKey = Join-Path $env:USERPROFILE '.ssh\openarm_vm_ed25519'
if (Get-NetTCPConnection -State Listen -LocalPort $Port -ErrorAction SilentlyContinue) {
    throw "Local port $Port is already in use. Inspect existing tunnels before starting another."
}
$taskRun = Join-Path $taskRoot ('tunnels\' + (Get-Date).ToUniversalTime().ToString('yyyyMMddTHHmmssZ') + '_' + [guid]::NewGuid().ToString('N').Substring(0,8))
New-Item -ItemType Directory -Path $taskRun -ErrorAction Stop | Out-Null
$taskProcesses = @()
$taskVmArgs = @('-i', $taskKey, '-o', 'IdentitiesOnly=yes', '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes', '-o', 'ConnectTimeout=8')
try {
    $taskForward = Start-Process -FilePath $taskSsh -ArgumentList @(
        '-N', '-o', 'BatchMode=yes', '-o', 'ExitOnForwardFailure=yes', '-o', 'ServerAliveInterval=30',
        '-o', 'ServerAliveCountMax=3', '-L', "127.0.0.1:${Port}:127.0.0.1:8000", 'autodl'
    ) -WindowStyle Hidden -RedirectStandardOutput (Join-Path $taskRun 'autodl.stdout.log') -RedirectStandardError (Join-Path $taskRun 'autodl.stderr.log') -PassThru
    $taskProcesses += $taskForward
    Start-Sleep -Seconds 1
    $taskForward.Refresh()
    if ($taskForward.HasExited) { throw 'AutoDL tunnel exited; inspect its stderr log.' }
    $taskHealth = Invoke-WebRequest -UseBasicParsing -Uri "http://127.0.0.1:$Port/healthz" -TimeoutSec 10
    if ($taskHealth.Content.Trim() -ne 'OK') { throw 'Unexpected model health response.' }
    $taskReverse = Start-Process -FilePath $taskSsh -ArgumentList ($taskVmArgs + @(
        '-N', '-o', 'ExitOnForwardFailure=yes', '-o', 'ServerAliveInterval=30', '-o', 'ServerAliveCountMax=3',
        '-R', "127.0.0.1:${Port}:127.0.0.1:$Port", 'timesame@192.168.142.128'
    )) -WindowStyle Hidden -RedirectStandardOutput (Join-Path $taskRun 'ubuntu.stdout.log') -RedirectStandardError (Join-Path $taskRun 'ubuntu.stderr.log') -PassThru
    $taskProcesses += $taskReverse
    Start-Sleep -Seconds 1
    $taskReverse.Refresh()
    if ($taskReverse.HasExited) { throw 'Ubuntu reverse tunnel exited; inspect its stderr log.' }
    $taskProbe = "python3 -c 'import urllib.request; print(urllib.request.urlopen(""http://127.0.0.1:$Port/healthz"",timeout=10).read().decode().strip())'"
    $taskVmHealth = & $taskSsh @taskVmArgs 'timesame@192.168.142.128' $taskProbe
    if ($LASTEXITCODE -ne 0 -or ($taskVmHealth -join "`n").Trim() -ne 'OK') { throw 'Ubuntu could not reach the model through both tunnels.' }
    $taskState = [ordered]@{
        endpoint = "ws://127.0.0.1:$Port"
        vmTarget = 'timesame@192.168.142.128'
        sshPath = $taskSsh
        processes = @($taskProcesses | ForEach-Object { [ordered]@{ id = $_.Id; startTimeUtc = $_.StartTime.ToUniversalTime().ToString('o') } })
    }
    $taskStatePath = Join-Path $taskRun 'state.json'
    $taskState | ConvertTo-Json -Depth 5 | Set-Content -LiteralPath $taskStatePath -Encoding utf8
    [ordered]@{ passed = $true; endpoint = $taskState.endpoint; state = $taskStatePath } | ConvertTo-Json -Compress
} catch {
    foreach ($taskProcess in $taskProcesses) {
        $taskProcess.Refresh()
        if (-not $taskProcess.HasExited) { Stop-Process -Id $taskProcess.Id }
    }
    throw
}
