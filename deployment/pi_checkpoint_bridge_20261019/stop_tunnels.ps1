[CmdletBinding()]
param([Parameter(Mandatory=$true)][string]$StatePath)
$ErrorActionPreference = 'Stop'
$taskState = Get-Content -LiteralPath $StatePath -Raw | ConvertFrom-Json
foreach ($taskRecord in $taskState.processes) {
    $taskProcess = Get-Process -Id $taskRecord.id -ErrorAction SilentlyContinue
    if (-not $taskProcess) { continue }
    if ($taskProcess.Path -ne $taskState.sshPath -or $taskProcess.StartTime.ToUniversalTime().ToString('o') -ne $taskRecord.startTimeUtc) {
        throw "PID $($taskRecord.id) no longer matches the recorded SSH tunnel; it was not stopped."
    }
    Stop-Process -Id $taskProcess.Id
}
Write-Output 'Recorded SSH tunnels stopped.'
