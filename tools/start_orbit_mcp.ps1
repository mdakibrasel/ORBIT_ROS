# VS Code MCP entrypoint: start/verify one Webots house, wait for port 1235,
# then run the persistent stdio MCP server once.
param(
    [int]$Port = 1235,
    [int]$TimeoutSec = 60,
    [int]$RetryIntervalMs = 150
)
$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
Set-Location $root
$py = Join-Path $root ".venv\Scripts\python.exe"
if (-not (Test-Path $py)) { [Console]::Error.WriteLine("[orbit-launch] ERROR: .venv Python not found at $py"); exit 1 }

$existingMcp = Get-CimInstance Win32_Process | Where-Object {
    $_.Name -in @("python.exe", "pythonw.exe") -and
    $_.CommandLine -and
    $_.CommandLine -match [regex]::Escape((Join-Path $root "orbit_mcp_server.py"))
}
if ($existingMcp) {
    $pids = ($existingMcp | ForEach-Object { $_.ProcessId }) -join ", "
    [Console]::Error.WriteLine("[orbit-launch] ERROR: orbit_nao MCP controller already running (PID $pids).")
    [Console]::Error.WriteLine("[orbit-launch] Stop the existing session with .\tools\stop_orbit.ps1, then launch again.")
    exit 1
}

$listener = Get-NetTCPConnection -State Listen -LocalPort $Port -ErrorAction SilentlyContinue | Select-Object -First 1
$webots = Get-Process -Name "webots-bin", "webots" -ErrorAction SilentlyContinue
if (-not $listener -and -not $webots) {
    [Console]::Error.WriteLine("[orbit-launch] STARTING: launching Webots house")
    & (Join-Path $root "start_webots.ps1") 2>&1 | ForEach-Object { [Console]::Error.WriteLine($_) }
}

$deadline = (Get-Date).AddSeconds($TimeoutSec)
while ((Get-Date) -lt $deadline) {
    $probe = [System.Net.Sockets.TcpClient]::new()
    try {
        $probe.Connect("127.0.0.1", $Port)
        [Console]::Error.WriteLine("[orbit-launch] READY: Webots port $Port is listening; starting persistent orbit_nao MCP server")
        & $py (Join-Path $root "orbit_mcp_server.py") --robot nao --sim webots --keep-alive
        $serverExit = $LASTEXITCODE
        [Console]::Error.WriteLine("[orbit-launch] STOPPED: MCP server exited with code $serverExit; not restarting automatically")
        exit $serverExit
    } catch {
        Start-Sleep -Milliseconds $RetryIntervalMs
    } finally {
        $probe.Close()
    }
}
[Console]::Error.WriteLine("[orbit-launch] ERROR: Webots did not open controller port $Port within $TimeoutSec s. Check the Webots console and run .\run.ps1 -Mode health.")
exit 2
