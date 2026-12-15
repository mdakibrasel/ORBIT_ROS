param(
    [ValidateSet("menu","start","server","mcp","logs","hold","chat","voice","selftest","benchmark","livecommands","experiment","health","test","setup","stop","capture","evidence","evidence-task","evidence-export")]
    [string]$Mode = "menu",
    [string]$Provider = "gemini",
    [string]$Model = "",
    [string]$Language = "",
    [ValidateSet("01_Webots_Environment","02_System_Architecture","03_Robot_Execution","04_Task_Execution","05_Safety_and_Recovery","06_Benchmark_Results","07_Isaac_Sim")]
    [string]$Category = "01_Webots_Environment",
    [string]$Scenario = "manual",
    [string]$StartRoom = "",
    [string]$Tool = "",
    [string]$ArgsJson = "{}",
    [double]$Interval = 5,
    [double]$Duration = 0,
    [int]$Port = 0,
    [int]$TimeoutSec = 60,
    [int]$RetryIntervalMs = 150,
    [int]$StopTimeoutSec = 20,
    [switch]$AutoEvidence,
    [switch]$Fake,
    [switch]$VerifyRobot
)

$ErrorActionPreference = "Stop"
$root = $PSScriptRoot
$RuntimeFile = Join-Path $root ".orbit_runtime.json"
$DefaultPort = if ($env:ORBIT_WEBOTS_PORT -match '^\d+$') { [int]$env:ORBIT_WEBOTS_PORT } else { 21235 }   # outside every OS dynamic (ephemeral) port range, see orbit_ros/ports.py

function Test-PortListening([int]$TestPort) {
    $client = [System.Net.Sockets.TcpClient]::new()
    try { $client.Connect("127.0.0.1", $TestPort); return $true } catch { return $false } finally { $client.Dispose() }
}

function Test-PortFree([int]$TestPort) {
    if (Test-PortListening $TestPort) { return $false }
    $listener = [System.Net.Sockets.TcpListener]::new([System.Net.IPAddress]::Loopback, $TestPort)
    $listener.ExclusiveAddressUse = $true
    try { $listener.Start(); return $true } catch { return $false } finally { $listener.Stop() }
}

function Get-FreePort([int]$Preferred, [int]$Span = 64) {
    for ($p = $Preferred; $p -le [Math]::Min($Preferred + $Span, 65535); $p++) { if (Test-PortFree $p) { return $p } }
    throw "No free port in $Preferred..$($Preferred + $Span)."
}

function Read-OrbitRuntime {
    if (-not (Test-Path -LiteralPath $RuntimeFile)) { return $null }
    try { return Get-Content -LiteralPath $RuntimeFile -Raw | ConvertFrom-Json } catch { return $null }
}

function Write-OrbitRuntime([int]$SelectedPort, $ProcessId) {
    $data = [ordered]@{ port = $SelectedPort; selected_by = $script:PortSelectedBy; host = "127.0.0.1"; url = "tcp://127.0.0.1:$SelectedPort/orbit_nao"; pid = $ProcessId
        world = (Join-Path $root "webots\worlds\orbit_house.wbt"); platform = "win32"; started = (Get-Date).ToUniversalTime().ToString("yyyy-MM-ddTHH:mm:ssZ") }
    $tmp = "$RuntimeFile.tmp"
    $data | ConvertTo-Json | Set-Content -LiteralPath $tmp -Encoding UTF8
    Move-Item -LiteralPath $tmp -Destination $RuntimeFile -Force
}

$script:PortSelectedBy = "default"
function Set-OrbitPort([int]$SelectedPort, [string]$How = "") {
    $script:Port = $SelectedPort
    if ($How) { $script:PortSelectedBy = $How }
    $env:WEBOTS_CONTROLLER_URL = "tcp://127.0.0.1:$SelectedPort/orbit_nao"
}

if (-not $PSBoundParameters.ContainsKey("Port") -or $Port -le 0) {
    $runtime = Read-OrbitRuntime
    if ($env:WEBOTS_CONTROLLER_URL -match '^tcp://[^:/]+:(\d+)') { $Port = [int]$Matches[1]; $script:PortSelectedBy = "WEBOTS_CONTROLLER_URL" }
    elseif ($runtime -and $runtime.port -and (Test-PortListening ([int]$runtime.port))) { $Port = [int]$runtime.port; $script:PortSelectedBy = "runtime record" }
    else { $Port = $DefaultPort; $script:PortSelectedBy = $(if ($env:ORBIT_WEBOTS_PORT) { "ORBIT_WEBOTS_PORT" } else { "default" }) }
} else { $script:PortSelectedBy = "-Port" }
Set-OrbitPort $Port
Set-Location $root

function Show-OrbitMenu {
    Add-Type -AssemblyName System.Windows.Forms
    $choice = [System.Windows.Forms.MessageBox]::Show(
        "Choose Yes to start ORBIT or No to stop this project's ORBIT processes.",
        "ORBIT launcher",
        [System.Windows.Forms.MessageBoxButtons]::YesNoCancel,
        [System.Windows.Forms.MessageBoxIcon]::Question
    )
    switch ([string]$choice) {
        "Yes" { return "start" }
        "No" { return "stop" }
        default { return "cancel" }
    }
}

function Write-OrbitMessage([string]$Message) {
    if ($script:Mode -eq "mcp") {
        [Console]::Error.WriteLine($Message)
    } else {
        Write-Host $Message
    }
}

function Find-WebotsExe([string]$ProjectRoot) {
    $exePaths = @(
        "\msys64\ucrt64\bin\webots.exe", "\msys64\ucrt64\bin\webots-bin.exe",
        "\msys64\mingw64\bin\webots.exe", "\msys64\mingw64\bin\webots-bin.exe"
    )
    $homes = @()
    if ($env:WEBOTS_HOME) { $homes += $env:WEBOTS_HOME }
    $envFile = Join-Path $ProjectRoot ".env"
    if (Test-Path $envFile) {
        Get-Content $envFile | ForEach-Object {
            if ($_ -match '^\s*WEBOTS_HOME\s*=\s*([^#]+?)\s*(#.*)?$') { $homes += $Matches[1].Trim().Trim('"') }
        }
    }
    foreach ($webotsHome in ($homes | Where-Object { $_ } | Select-Object -Unique)) {
        foreach ($exePath in $exePaths) {
            $candidate = $webotsHome.TrimEnd('\') + $exePath
            if (Test-Path -LiteralPath $candidate) { return $candidate }
        }
    }
    if ($env:ProgramFiles) { $homes += (Join-Path $env:ProgramFiles "Webots") }
    $homes += "C:\Program Files\Webots"
    if ($env:LOCALAPPDATA) { $homes += (Join-Path $env:LOCALAPPDATA "Programs\Webots") }
    $keys = @(
        "HKLM:\Software\Microsoft\Windows\CurrentVersion\Uninstall\*",
        "HKLM:\Software\WOW6432Node\Microsoft\Windows\CurrentVersion\Uninstall\*",
        "HKCU:\Software\Microsoft\Windows\CurrentVersion\Uninstall\*"
    )
    foreach ($key in $keys) {
        Get-ItemProperty -Path $key -ErrorAction SilentlyContinue |
            Where-Object { $_.PSObject.Properties["DisplayName"] -and "$($_.DisplayName)" -like "Webots*" } |
            ForEach-Object {
                if ($_.PSObject.Properties["InstallLocation"] -and $_.InstallLocation) { $homes += "$($_.InstallLocation)".TrimEnd('\') }
                $appPath = $_.PSObject.Properties["Inno Setup: App Path"]
                if ($appPath -and $appPath.Value) { $homes += "$($appPath.Value)".TrimEnd('\') }
            }
    }
    $candidates = @($homes | Where-Object {
        $_
    } | ForEach-Object {
        $webotsHome = $_.TrimEnd('\')
        foreach ($exePath in $exePaths) { $webotsHome + $exePath }
    })
    foreach ($commandName in @("webots.exe", "webots-bin.exe")) {
        $onPath = Get-Command $commandName -ErrorAction SilentlyContinue | Select-Object -First 1
        if ($onPath) { $candidates += $onPath.Source }
    }
    Get-PSDrive -PSProvider FileSystem -ErrorAction SilentlyContinue | ForEach-Object {
        foreach ($subfolder in @("Webots", "Program Files\Webots", "Program Files (x86)\Webots")) {
            $webotsHome = $_.Root.TrimEnd('\') + "\$subfolder"
            foreach ($exePath in $exePaths) { $candidates += $webotsHome + $exePath }
        }
    }
    return ($candidates | Where-Object { $_ -and (Test-Path $_) } | Select-Object -First 1)
}

function Get-WebotsHome([string]$Exe) {
    if (-not $Exe) { return $null }
    return (Split-Path (Split-Path (Split-Path (Split-Path $Exe -Parent) -Parent) -Parent) -Parent)
}

function Get-VenvPython {
    $python = Join-Path $root ".venv\Scripts\python.exe"
    if (-not (Test-Path -LiteralPath $python)) {
        throw "Python environment not found. Run START_STOP_ORBIT.ps1 -Mode setup."
    }
    return $python
}

function Test-ControllerPort {
    param([int]$TestPort = $Port)
    $client = [System.Net.Sockets.TcpClient]::new()
    try { $client.Connect("127.0.0.1", $TestPort); return $true }
    catch { return $false }
    finally { $client.Dispose() }
}

function Get-WebotsListenPorts([int]$RootPid) {
    # ports the started Webots (webots.exe and its children, e.g. webots-bin.exe) listens on
    $ids = @($RootPid); $queue = @($RootPid)
    while ($queue.Count) {
        $next = @(Get-CimInstance Win32_Process -Filter "ParentProcessId=$($queue[0])" -ErrorAction SilentlyContinue | ForEach-Object { [int]$_.ProcessId })
        $queue = @($queue | Select-Object -Skip 1) + $next; $ids += $next
    }
    @(Get-NetTCPConnection -State Listen -ErrorAction SilentlyContinue | Where-Object { $_.OwningProcess -in $ids } | ForEach-Object { [int]$_.LocalPort } | Sort-Object -Unique)
}

function Test-DynamicPortRange([int]$TestPort) {
    $out = netsh int ipv4 show dynamicport tcp 2>$null | Out-String
    if ($out -match 'Start Port\s*:\s*(\d+)[\s\S]*?Number of Ports\s*:\s*(\d+)') {
        $lo = [int]$Matches[1]; $hi = $lo + [int]$Matches[2] - 1
        if ($TestPort -ge $lo -and $TestPort -le $hi) {
            Write-OrbitMessage "[ORBIT] WARNING: port $TestPort is inside this computer's dynamic port range $lo-$hi; the system can give it to any program's listener, and Webots then moves to another port. Use the default 21235."
        }
    }
}

function Wait-ControllerPort {
    param([int]$WaitSeconds = 60)
    $deadline = (Get-Date).AddSeconds($WaitSeconds)
    while ((Get-Date) -lt $deadline) {
        if (Test-ControllerPort $Port) { return $true }
        Start-Sleep -Milliseconds 150
    }
    return $false
}

function Start-OrbitWebots {
    $world = Join-Path $root "webots\worlds\orbit_house.wbt"
    $listener = Get-NetTCPConnection -State Listen -LocalPort $Port -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($listener) {
        $owner = Get-CimInstance Win32_Process -Filter "ProcessId=$($listener.OwningProcess)" -ErrorAction SilentlyContinue
        if (-not $owner -or -not (Test-OrbitWebotsProcess -Process $owner -WorldPath $world -ListenPort $Port)) {
            $busy = $Port
            Set-OrbitPort (Get-FreePort ($Port + 1)) "fallback: $busy was busy"
            Write-OrbitMessage "[ORBIT] Port $busy is in use by another program (PID $($listener.OwningProcess)); using port $Port."
        }
    } elseif (-not (Test-PortFree $Port)) {
        $busy = $Port
        Set-OrbitPort (Get-FreePort ($Port + 1)) "fallback: $busy was busy"
    }
    $alreadyRunning = @(Get-WebotsProcesses | Where-Object {
        Test-OrbitWebotsProcess -Process $_ -WorldPath $world -ListenPort $Port
    })
    if ($alreadyRunning) {
        Write-OrbitMessage "[ORBIT] This project's Webots world is already running; reusing it."
        Write-OrbitMessage "[ORBIT] World-file edits need Reload World in Webots to take effect; reloading resets simulation time and robot pose."
    } else {
        $exe = Find-WebotsExe -ProjectRoot $root
        if (-not $exe) { throw "Webots was not found. Install Webots or set WEBOTS_HOME in .env." }
        if (-not (Test-Path -LiteralPath $world)) { throw "Missing Webots world: $world" }
        $webotsHome = Get-WebotsHome -Exe $exe
        if ($webotsHome) {
            $env:WEBOTS_HOME = $webotsHome
            $env:PATH = (Split-Path $exe -Parent) + [System.IO.Path]::PathSeparator + $env:PATH
        }
        Test-DynamicPortRange $Port
        for ($attempt = 1; ; $attempt++) {
            Write-OrbitMessage "[ORBIT] Starting Webots on port ${Port}: $world"
            # --stdout/--stderr copy the Webots console (motor-limit warnings, controller connects) into logs\webots\, as
            # orbit_webots.py does (fix log #107/#118): without them the server start lost the console.
            $consoleDir = Join-Path $root "logs\webots"
            New-Item -ItemType Directory -Force -Path $consoleDir | Out-Null
            $consoleBase = Join-Path $consoleDir ("webots_console_" + (Get-Date).ToUniversalTime().ToString("yyyyMMddTHHmmss"))
            $proc = Start-Process -FilePath $exe -ArgumentList @("--mode=realtime", "--port=$Port", "--stdout", "--stderr", "`"$world`"") `
                -RedirectStandardOutput "$consoleBase.log" -RedirectStandardError "$consoleBase.err.log" -PassThru
            Write-OrbitMessage "[ORBIT] Webots console: $consoleBase.log"
            $deadline = (Get-Date).AddSeconds(60); $opened = @()
            while (-not $opened.Count -and (Get-Date) -lt $deadline) {
                $opened = @(Get-WebotsListenPorts $proc.Id | Where-Object { $_ -ge $Port -and $_ -le $Port + 64 })
                if (-not $opened.Count) { Start-Sleep -Milliseconds 250 }
            }
            if (-not $opened.Count) { throw "Webots did not open controller port $Port within 60 seconds." }
            if ($opened[0] -eq $Port) { break }
            # Webots silently moves to the next port when the one asked for was taken while it started. Its command
            # line would then name a port it does not listen on, so stop it and start again on a port checked free.
            Write-OrbitMessage "[ORBIT] Port $Port was taken while Webots started (Webots listens on $($opened[0])); restarting it on a free port."
            Stop-Process -Id $proc.Id -Force -ErrorAction SilentlyContinue
            Get-WebotsProcesses | Where-Object { $_.CommandLine -and $_.CommandLine.IndexOf("--port=$Port", [System.StringComparison]::OrdinalIgnoreCase) -ge 0 -and
                $_.CommandLine.IndexOf($world, [System.StringComparison]::OrdinalIgnoreCase) -ge 0 } | ForEach-Object { Stop-Process -Id $_.ProcessId -Force -ErrorAction SilentlyContinue }
            if ($attempt -ge 3) { throw "Webots could not keep a controller port after 3 attempts." }
            $busy = $Port; Set-OrbitPort (Get-FreePort ($opened[0] + 1)) "fallback: $busy was taken at start"
        }
    }
    if (-not (Wait-ControllerPort 60)) {
        throw "Controller port 127.0.0.1:$Port did not become ready within 60 seconds."
    }
    Assert-OrbitControllerOwner $Port
    $owner = Get-NetTCPConnection -State Listen -LocalPort $Port -ErrorAction SilentlyContinue | Select-Object -First 1
    Write-OrbitRuntime $Port $(if ($owner) { [int]$owner.OwningProcess } else { $null })
    Write-OrbitMessage "[ORBIT] Webots controller is ready on port $Port."
}

function Invoke-OrbitSetup {
    Write-Host "== ORBIT setup"
    $pythonCommand = $null
    foreach ($candidate in @("py", "python", "python3")) {
        if (Get-Command $candidate -ErrorAction SilentlyContinue) {
            $version = & $candidate -c "import sys; print(sys.version_info[0]*100+sys.version_info[1])" 2>$null
            if ($version -and ([int]$version -ge 310)) { $pythonCommand = $candidate; break }
        }
    }
    if (-not $pythonCommand) { throw "Python 3.10+ is required. Install Python and enable Add Python to PATH." }

    $python = Join-Path $root ".venv\Scripts\python.exe"
    if (-not (Test-Path -LiteralPath $python)) {
        & $pythonCommand -m venv (Join-Path $root ".venv") | Out-Host
    }
    if ($LASTEXITCODE -ne 0) { throw "Creating the Python environment failed." }

    & $python -m pip install --upgrade pip | Out-Host
    if ($LASTEXITCODE -ne 0) { throw "Updating pip failed." }
    & $python -m pip install -r (Join-Path $root "requirements.txt") | Out-Host
    if ($LASTEXITCODE -ne 0) { throw "Dependency installation failed." }

    $envFile = Join-Path $root ".env"
    if (-not (Test-Path -LiteralPath $envFile)) {
        Copy-Item (Join-Path $root ".env.example") $envFile
    }
    & $python (Join-Path $root "scripts\check_env.py") | Out-Host

    try {
        $exe = Find-WebotsExe -ProjectRoot $root
        if (-not $exe) { throw "Webots was not found." }
        $webotsHome = Get-WebotsHome -Exe $exe
        $lines = Get-Content $envFile
        if (-not ($lines -match '^\s*WEBOTS_HOME\s*=')) {
            Add-Content -Path $envFile -Value "`r`nWEBOTS_HOME=$webotsHome" -Encoding UTF8
        }
        Write-Host "Webots found: $exe"
    } catch {
        Write-Warning $_.Exception.Message
    }

    & $python -m pytest -m "not live" -q | Out-Host
    $script:SetupExitCode = $LASTEXITCODE
}

function Start-Orbit {
    $python = Join-Path $root ".venv\Scripts\python.exe"
    if (-not (Test-Path -LiteralPath $python)) {
        Write-Host "[ORBIT] First run: preparing the Python environment. This may take several minutes."
        Invoke-OrbitSetup
        $setupExit = $script:SetupExitCode
        if ($setupExit -ne 0) { throw "Setup tests failed with exit code $setupExit." }
    }
    Start-OrbitWebots

    $code = Get-Command code -ErrorAction SilentlyContinue
    if ($code) {
        & $code.Source --new-window $root
        if ($LASTEXITCODE -ne 0) { Write-Warning "[ORBIT] VS Code did not open. Open this folder in VS Code." }
    } else {
        Write-OrbitMessage "[ORBIT] VS Code CLI was not found. Open this folder in VS Code."
    }
    Write-OrbitMessage "[ORBIT] Use VS Code Agent chat; it will start the MCP server when its tools are needed."
}

function Assert-NoExistingMcpController {
    $serverPath = [regex]::Escape((Join-Path $root "orbit_mcp_server.py"))
    $existing = @(Get-CimInstance Win32_Process | Where-Object {
        $_.Name -in @("python.exe", "pythonw.exe") -and $_.CommandLine -and $_.CommandLine -match $serverPath
    })
    if ($existing.Count) {
        $pids = ($existing | ForEach-Object { $_.ProcessId }) -join ", "
        throw "ORBIT MCP controller already running for this checkout (PID $pids). Stop it before starting chat or voice."
    }
}

function Get-ProjectProcesses {
    @(Get-CimInstance Win32_Process | Where-Object {
        $_.CommandLine -and $_.CommandLine.IndexOf($root, [System.StringComparison]::OrdinalIgnoreCase) -ge 0
    })
}

function Stop-ExactProcesses([object[]]$Processes) {
    foreach ($process in $Processes) {
        try {
            Stop-Process -Id ([int]$process.ProcessId) -ErrorAction Stop
            Write-OrbitMessage "[ORBIT] Stopped PID $($process.ProcessId) ($($process.Name))."
        } catch {
            if (Get-Process -Id ([int]$process.ProcessId) -ErrorAction SilentlyContinue) {
                Write-Warning "[ORBIT] Could not stop PID $($process.ProcessId): $($_.Exception.Message)"
            }
        }
    }
}

function Stop-Orbit {
    $world = Join-Path $root "webots\worlds\orbit_house.wbt"
    $projectProcesses = @(Get-ProjectProcesses)
    $mcpProcesses = @($projectProcesses | Where-Object {
        $_.Name -in @("python.exe", "pythonw.exe") -and $_.CommandLine -match "orbit_mcp_server\.py"
    })
    $logProcesses = @($projectProcesses | Where-Object {
        $_.Name -in @("powershell.exe", "pwsh.exe") -and
        $_.CommandLine -match [regex]::Escape((Join-Path $root "START_STOP_ORBIT.ps1")) -and
        $_.CommandLine -match '(?i)-Mode\s+logs'
    })
    Stop-ExactProcesses ($mcpProcesses + $logProcesses)

    $deadline = (Get-Date).AddSeconds($StopTimeoutSec)
    do {
        Start-Sleep -Milliseconds 250
        $remainingMcp = @(Get-ProjectProcesses | Where-Object {
            ($_.Name -in @("python.exe", "pythonw.exe") -and $_.CommandLine -match "orbit_mcp_server\.py") -or
            ($_.Name -in @("powershell.exe", "pwsh.exe") -and
                $_.CommandLine -match [regex]::Escape((Join-Path $root "START_STOP_ORBIT.ps1")) -and
                $_.CommandLine -match '(?i)-Mode\s+logs')
        })
    } while ($remainingMcp.Count -and (Get-Date) -lt $deadline)

    $webotsProcesses = @(Get-ProjectProcesses | Where-Object {
        $_.Name -in @("webots.exe", "webots-bin.exe") -and
        $_.CommandLine.IndexOf($world, [System.StringComparison]::OrdinalIgnoreCase) -ge 0
    })
    Stop-ExactProcesses $webotsProcesses

    $deadline = (Get-Date).AddSeconds($StopTimeoutSec)
    do {
        Start-Sleep -Milliseconds 250
        $remaining = @(Get-ProjectProcesses | Where-Object {
            ($_.Name -in @("python.exe", "pythonw.exe") -and $_.CommandLine -match "orbit_mcp_server\.py") -or
            ($_.Name -in @("powershell.exe", "pwsh.exe") -and
                $_.CommandLine -match [regex]::Escape((Join-Path $root "START_STOP_ORBIT.ps1")) -and
                $_.CommandLine -match '(?i)-Mode\s+logs') -or
            ($_.Name -in @("webots.exe", "webots-bin.exe") -and
                $_.CommandLine.IndexOf($world, [System.StringComparison]::OrdinalIgnoreCase) -ge 0)
        })
    } while ($remaining.Count -and (Get-Date) -lt $deadline)

    $listener = Get-NetTCPConnection -State Listen -LocalPort $Port -ErrorAction SilentlyContinue |
        Select-Object -First 1
    if ($remaining.Count) {
        Write-OrbitMessage "[ORBIT] ERROR: shutdown timed out; remaining project processes: $($remaining.ProcessId -join ', ')"
        return 1
    }
    if ($listener -and (@(Get-ProjectProcesses) | Where-Object { $_.ProcessId -eq $listener.OwningProcess })) {
        Write-OrbitMessage "[ORBIT] ERROR: port $Port is still owned by PID $($listener.OwningProcess); shutdown is not confirmed."
        return 1
    }
    Remove-Item -LiteralPath $RuntimeFile -ErrorAction SilentlyContinue
    Write-OrbitMessage "[ORBIT] Stopped and verified: project processes are gone and port $Port is free."
    return 0
}

function Invoke-OrbitHealth {
    $client = [System.Net.Sockets.TcpClient]::new()
    try {
        $client.Connect("127.0.0.1", $Port)
        Write-OrbitMessage "[health] READY: Webots controller port $Port is listening."
    } catch {
        Write-OrbitMessage "[health] NOT READY: nothing is listening on 127.0.0.1:$Port. Run START_STOP_ORBIT.ps1 -Mode server first."
        $script:HealthExitCode = 2
        return
    } finally {
        $client.Close()
    }
    if ($VerifyRobot) {
        $python = Join-Path $root ".venv\Scripts\python.exe"
        if (-not (Test-Path -LiteralPath $python)) {
            Write-OrbitMessage "[health] NOT READY: .venv Python was not found at $python."
            $script:HealthExitCode = 1
            return
        }
        & $python (Join-Path $root "orbit_mcp_server.py") --health-check --verify-robot --robot nao --sim webots
        $script:HealthExitCode = $LASTEXITCODE
        return
    }
    $script:HealthExitCode = 0
}

function Write-OrbitLiveLogEntry {
    param($Entry)
    if ($Entry.event -eq "load_scene") {
        $pose = $Entry.pose
        $arguments = ConvertTo-Json -InputObject @{ scene = $Entry.scene } -Compress
        Write-Host "[LIVE] load_scene $arguments -> ok"
        Write-Host ("[CONTROLLER] Connected: {0}, room={1}, pose=({2}, {3})" -f
            $Entry.simulator, $Entry.scene, $pose.x, $pose.y) -ForegroundColor Green
        return
    }
    if ($Entry.event -eq "call") {
        $tool = $Entry.call.tool
        $arguments = ConvertTo-Json -InputObject $Entry.call.args -Compress -Depth 12
        $status = $Entry.status
        $message = [string]$Entry.message
        if ($message.Length -gt 240) { $message = $message.Substring(0, 237) + "..." }
        Write-Host ("[LIVE] {0} {1} -> {2}{3}" -f
            $tool, $arguments, $status, $(if ($message) { ": $message" } else { "" }))
        return
    }
    if ($Entry.event -eq "motion") {
        $motion = [string]$Entry.motion
        $status = [string]$Entry.status
        $message = [string]$Entry.message
        if ($message.Length -gt 240) { $message = $message.Substring(0, 237) + "..." }
        $details = ConvertTo-Json -InputObject @{
            pose = $Entry.pose
            target = $Entry.target
            next_waypoint = $Entry.next_waypoint
            motions_completed = $Entry.motions_completed
            cleaning_active = $Entry.cleaning_active
            cleaning_cells = $Entry.cleaning_cells
        } -Compress -Depth 8
        Write-Host ("[MOTION] {0} -> {1}{2} {3}" -f
            $motion, $status, $(if ($message) { ": $message" } else { "" }), $details)
    }
}

function Show-OrbitLiveTerminal {
    $results = Join-Path $root "results_mcp"
    $monitorStarted = [DateTime]::UtcNow
    $logOffsets = @{}
    $webotsReady = $false
    $webotsLostAt = $null

    Write-Host "[ORBIT] Live controller terminal started."
    Write-Host "[ORBIT] Waiting for Webots controller port $Port..."
    Write-Host "[ORBIT] MCP robot commands and guarded motion steps/results will appear here."
    while ($true) {
        $controllerListener = Get-NetTCPConnection -State Listen -LocalPort $Port -ErrorAction SilentlyContinue |
            Select-Object -First 1
        if ($controllerListener) {
            if (-not $webotsReady) {
                Write-Host "[STARTUP] Webots controller port $Port is listening." -ForegroundColor Green
                $webotsReady = $true
            }
            $webotsLostAt = $null
        } elseif ($webotsReady) {
            if (-not $webotsLostAt) { $webotsLostAt = [DateTime]::UtcNow }
            elseif (([DateTime]::UtcNow - $webotsLostAt).TotalSeconds -ge 5) {
                Write-Host "[ORBIT] Webots stopped; closing the live controller monitor."
                return
            }
        }

        if (Test-Path -LiteralPath $results) {
            $latestLog = Get-ChildItem -LiteralPath $results -Filter "nao_session_*.jsonl" -File |
                Sort-Object CreationTimeUtc, Name | Select-Object -Last 1
            if ($latestLog) {
                $logPath = $latestLog.FullName
                if (-not $logOffsets.ContainsKey($logPath)) {
                    if ($latestLog.CreationTimeUtc -ge $monitorStarted.AddSeconds(-3)) {
                        $logOffsets[$logPath] = 0L
                        Write-Host "[MCP] Live session detected; waiting for controller attachment."
                    } else {
                        $logOffsets[$logPath] = [long]$latestLog.Length
                    }
                }

                $stream = [System.IO.File]::Open(
                    $logPath,
                    [System.IO.FileMode]::Open,
                    [System.IO.FileAccess]::Read,
                    [System.IO.FileShare]::ReadWrite
                )
                try {
                    $offset = [long]$logOffsets[$logPath]
                    if ($stream.Length -lt $offset) { $offset = 0 }
                    $stream.Position = $offset
                    $remaining = [int]($stream.Length - $offset)
                    if ($remaining -gt 0) {
                        $buffer = New-Object byte[] $remaining
                        $read = 0
                        while ($read -lt $remaining) {
                            $count = $stream.Read($buffer, $read, $remaining - $read)
                            if ($count -eq 0) { break }
                            $read += $count
                        }
                        $text = [System.Text.Encoding]::UTF8.GetString($buffer, 0, $read)
                        $lastNewline = $text.LastIndexOf("`n")
                        if ($lastNewline -ge 0) {
                            $completeText = $text.Substring(0, $lastNewline + 1)
                            foreach ($line in $completeText.Split("`n")) {
                                if (-not $line.Trim()) { continue }
                                try {
                                    $entry = $line | ConvertFrom-Json -ErrorAction Stop
                                    Write-OrbitLiveLogEntry $entry
                                } catch {
                                    Write-Warning "[ORBIT] Could not parse a complete MCP audit record: $($_.Exception.Message)"
                                }
                            }
                            $logOffsets[$logPath] = $offset + [System.Text.Encoding]::UTF8.GetByteCount($completeText)
                        }
                    }
                } finally {
                    $stream.Dispose()
                }
            }
        }
        Start-Sleep -Milliseconds 500
    }
}

function Get-WebotsProcesses {
    @(Get-CimInstance Win32_Process | Where-Object { $_.Name -in @("webots.exe", "webots-bin.exe") })
}

function Test-OrbitWebotsProcess {
    param($Process, [string]$WorldPath, [int]$ListenPort)
    if ($Process.Name -notin @("webots.exe", "webots-bin.exe") -or -not $Process.CommandLine) { return $false }
    return (
        $Process.CommandLine.IndexOf($WorldPath, [System.StringComparison]::OrdinalIgnoreCase) -ge 0 -and
        $Process.CommandLine.IndexOf("--port=$ListenPort", [System.StringComparison]::OrdinalIgnoreCase) -ge 0
    )
}

function Assert-OrbitControllerOwner([int]$ListenPort) {
    $listener = Get-NetTCPConnection -State Listen -LocalPort $ListenPort -ErrorAction SilentlyContinue | Select-Object -First 1
    if (-not $listener) { throw "No process is listening on controller port $ListenPort." }
    $owner = Get-CimInstance Win32_Process -Filter "ProcessId=$($listener.OwningProcess)" -ErrorAction SilentlyContinue
    $world = Join-Path $root "webots\worlds\orbit_house.wbt"
    if (-not $owner -or -not (Test-OrbitWebotsProcess -Process $owner -WorldPath $world -ListenPort $ListenPort)) {
        throw "Controller port $ListenPort is owned by PID $($listener.OwningProcess), not this project's Webots world."
    }
}

function Restart-OrbitWebotsForRecovery {
    param([string]$ProjectRoot, [int]$ListenPort)
    $worldPath = [System.IO.Path]::GetFullPath((Join-Path $ProjectRoot "webots\worlds\orbit_house.wbt"))
    $webotsProcesses = @(Get-WebotsProcesses)
    if (-not $webotsProcesses.Count) { return }
    $ownedProcesses = @($webotsProcesses | Where-Object {
        Test-OrbitWebotsProcess -Process $_ -WorldPath $worldPath -ListenPort $ListenPort
    })
    if ($ownedProcesses.Count -ne $webotsProcesses.Count) {
        throw "refusing to restart Webots: every running Webots process must match $worldPath on port $ListenPort"
    }

    $processIds = @($ownedProcesses | ForEach-Object { [int]$_.ProcessId })
    [Console]::Error.WriteLine("[orbit-launch] RECOVERY: closing the ORBIT Webots world; the simulation will reset to its start pose")
    foreach ($processId in $processIds) {
        $process = Get-Process -Id $processId -ErrorAction SilentlyContinue
        if ($process) { $null = $process.CloseMainWindow() }
    }

    $deadline = (Get-Date).AddSeconds(10)
    do {
        $remaining = @(Get-WebotsProcesses | Where-Object { $_.ProcessId -in $processIds })
        if (-not $remaining.Count) { return }
        Start-Sleep -Milliseconds 250
    } while ((Get-Date) -lt $deadline)

    foreach ($process in $remaining) {
        $current = Get-CimInstance Win32_Process -Filter "ProcessId=$($process.ProcessId)" -ErrorAction SilentlyContinue
        if (-not $current -or -not (Test-OrbitWebotsProcess -Process $current -WorldPath $worldPath -ListenPort $ListenPort)) {
            throw "Webots process identity changed during recovery; refusing to stop PID $($process.ProcessId)"
        }
        Stop-Process -Id $current.ProcessId -Force -ErrorAction Stop
    }
    $deadline = (Get-Date).AddSeconds(10)
    do {
        $remaining = @(Get-WebotsProcesses | Where-Object { $_.ProcessId -in $processIds })
        if (-not $remaining.Count) { return }
        Start-Sleep -Milliseconds 250
    } while ((Get-Date) -lt $deadline)
    throw "timed out closing the ORBIT Webots process(es): $($remaining.ProcessId -join ', ')"
}

function Start-OrbitMcpServer {
    $script:McpExitCode = 0
    $python = Join-Path $root ".venv\Scripts\python.exe"
    if (-not (Test-Path -LiteralPath $python)) {
        [Console]::Error.WriteLine("[orbit-launch] ERROR: .venv Python not found at $python")
        $script:McpExitCode = 1
        return
    }
    $recoveryMarker = Join-Path $root "results_mcp\.orbit_attach_existing"
    $maxRecoveryRestarts = 3
    $stableRunResetSec = 60

    $existingMcp = Get-CimInstance Win32_Process | Where-Object {
        $_.Name -in @("python.exe", "pythonw.exe") -and
        $_.CommandLine -and
        $_.CommandLine -match [regex]::Escape((Join-Path $root "orbit_mcp_server.py"))
    }
    if ($existingMcp) {
        $pids = ($existingMcp | ForEach-Object { $_.ProcessId }) -join ", "
        [Console]::Error.WriteLine("[orbit-launch] ERROR: orbit_nao MCP controller already running (PID $pids).")
        [Console]::Error.WriteLine("[orbit-launch] Stop the existing session with START_STOP_ORBIT.ps1 -Mode stop, then launch again.")
        $script:McpExitCode = 1
        return
    }

    $recoveryRestarts = 0
    while ($true) {
        $listener = Get-NetTCPConnection -State Listen -LocalPort $Port -ErrorAction SilentlyContinue | Select-Object -First 1
        $webots = @(Get-WebotsProcesses)
        if (-not $listener) {
            if ($webots.Count -and (Test-Path -LiteralPath $recoveryMarker)) {
                try {
                    Restart-OrbitWebotsForRecovery -ProjectRoot $root -ListenPort $Port
                } catch {
                    [Console]::Error.WriteLine("[orbit-launch] ERROR: automatic Webots restart failed: $($_.Exception.Message)")
                    $script:McpExitCode = 2
                    return
                }
                $webots = @(Get-WebotsProcesses)
            }
            if (-not $webots.Count) {
                [Console]::Error.WriteLine("[orbit-launch] STARTING: launching Webots house")
                try {
                    Start-OrbitWebots
                } catch {
                    [Console]::Error.WriteLine("[orbit-launch] ERROR: could not start Webots: $($_.Exception.Message)")
                    $script:McpExitCode = 2
                    return
                }
            }
        }

        $deadline = (Get-Date).AddSeconds($TimeoutSec)
        $ready = $false
        while ((Get-Date) -lt $deadline) {
            $probe = [System.Net.Sockets.TcpClient]::new()
            try {
                $probe.Connect("127.0.0.1", $Port)
                $ready = $true
            } catch {
            } finally {
                $probe.Close()
            }
            if ($ready) { break }
            Start-Sleep -Milliseconds $RetryIntervalMs
        }
        if (-not $ready) {
            [Console]::Error.WriteLine("[orbit-launch] ERROR: Webots did not open controller port $Port within $TimeoutSec s. Check the Webots console and run START_STOP_ORBIT.ps1 -Mode health.")
            $script:McpExitCode = 2
            return
        }
        try {
            Assert-OrbitControllerOwner $Port
        } catch {
            [Console]::Error.WriteLine("[orbit-launch] ERROR: $($_.Exception.Message)")
            $script:McpExitCode = 2
            return
        }

        $attachExisting = Test-Path -LiteralPath $recoveryMarker
        $serverArgs = @("--robot", "nao", "--sim", "webots", "--keep-alive")
        if ($attachExisting) {
            Remove-Item -LiteralPath $recoveryMarker -ErrorAction Stop
            $serverArgs += "--attach-existing"
            [Console]::Error.WriteLine("[orbit-launch] RECOVERY: attaching with motion locked until load_scene")
        }
        [Console]::Error.WriteLine("[orbit-launch] READY: Webots port $Port is listening; starting persistent orbit_nao MCP server")
        $serverStarted = Get-Date
        & $python (Join-Path $root "orbit_mcp_server.py") @serverArgs
        $serverExit = $LASTEXITCODE
        if ($serverExit -eq 0) {
            [Console]::Error.WriteLine("[orbit-launch] STOPPED: MCP server exited normally")
            $script:McpExitCode = 0
            return
        }
        if ($serverExit -ne 75) {
            [Console]::Error.WriteLine("[orbit-launch] ERROR: MCP server exited with code $serverExit; automatic recovery requires exit code 75")
            $script:McpExitCode = $serverExit
            return
        }

        New-Item -ItemType Directory -Path (Split-Path -Parent $recoveryMarker) -Force | Out-Null
        Set-Content -LiteralPath $recoveryMarker -Value "attach-existing" -Encoding Ascii
        [Console]::Error.WriteLine("[orbit-launch] RESTART_REQUIRED: recovery marker saved; motion will remain locked after restart")
        if (((Get-Date) - $serverStarted).TotalSeconds -ge $stableRunResetSec) { $recoveryRestarts = 0 }
        if ($recoveryRestarts -ge $maxRecoveryRestarts) {
            [Console]::Error.WriteLine("[orbit-launch] ERROR: stopped after $maxRecoveryRestarts rapid recovery restarts")
            $script:McpExitCode = 75
            return
        }
        $recoveryRestarts++
        [Console]::Error.WriteLine("[orbit-launch] RECOVERY: restarting the controller automatically (attempt $recoveryRestarts of $maxRecoveryRestarts)")
    }
}

if ($Mode -eq "menu") {
    $Mode = Show-OrbitMenu
    if ($Mode -eq "cancel") { exit 0 }
}
$script:Mode = $Mode

if ($Mode -eq "mcp") {
    Start-OrbitMcpServer
    exit $script:McpExitCode
}
if ($Mode -eq "logs") {
    Show-OrbitLiveTerminal
    exit 0
}
if ($Mode -eq "stop") {
    exit (Stop-Orbit)
}
if ($Mode -eq "health") {
    Invoke-OrbitHealth
    exit $script:HealthExitCode
}
if ($Mode -eq "setup") {
    try {
        Invoke-OrbitSetup
        exit $script:SetupExitCode
    }
    catch {
        Write-Error "[ORBIT] Setup failed: $($_.Exception.Message)"
        exit 1
    }
}
if ($Mode -eq "start") {
    try { Start-Orbit; exit 0 }
    catch {
        Write-Host "[ORBIT] START FAILED: $($_.Exception.Message)" -ForegroundColor Red
        Read-Host "Press Enter to close this window"
        exit 1
    }
}

if ($Mode -eq "voice" -and $Fake) { throw "-Mode voice requires Webots. Remove -Fake." }
if ($Fake) { $sim = "fake" } else { $sim = "webots" }
if (($sim -eq "webots") -and ($Mode -in @("chat", "voice"))) { Assert-NoExistingMcpController }

$python = Get-VenvPython
if ($AutoEvidence) { $env:ORBIT_EVIDENCE_CAPTURE = "1" }

if ($Mode -eq "evidence-export") {
    & $python "tools\capture_evidence.py" export
    exit $LASTEXITCODE
}
if ($Mode -eq "test") {
    & $python -m pytest -m "not live" -q
    exit $LASTEXITCODE
}

if ($sim -eq "webots") { Start-OrbitWebots }

switch ($Mode) {
    "server" {
        Write-Host "Webots is ready. VS Code connects directly to 127.0.0.1:$Port."
    }
    "hold" {
        if ($sim -ne "webots") { throw "-Mode hold needs Webots. Remove -Fake." }
        & $python orbit_mcp_server.py --robot nao --sim webots --keep-alive
        exit $LASTEXITCODE
    }
    "chat" {
        $chatArgs = @("orbit_chat.py", "--provider", $Provider)
        if ($Model) { $chatArgs += @("--model", $Model) }
        & $python @chatArgs -- --robot nao --sim $sim
        exit $LASTEXITCODE
    }
    "voice" {
        $voiceArgs = @("scripts\voice_chat.py", "--provider", $Provider, "--mode", "auto")   # same conversation pipeline as typed chat (auto: plan-conditioned actions)
        if ($Model) { $voiceArgs += @("--model", $Model) }
        if ($Language) { $voiceArgs += @("--language", $Language) }
        & $python @voiceArgs
        exit $LASTEXITCODE
    }
    "selftest" {
        & $python orbit_mcp_server.py --selftest --robot nao --sim $sim
        exit $LASTEXITCODE
    }
    "benchmark" {
        $benchmarkArgs = @("tools\nao_benchmark.py", "--sim", $sim)
        if ($Model) { $benchmarkArgs += @("--model", $Model) }
        & $python @benchmarkArgs
        exit $LASTEXITCODE
    }
    "livecommands" {
        if ($sim -ne "webots") { throw "-Mode livecommands needs Webots. Remove -Fake." }
        & $python "tools\live\all_commands_live.py"
        exit $LASTEXITCODE
    }
    "experiment" {
        Write-Host "Use: .\.venv\Scripts\python.exe .\tools\run_experiment.py <manifest.json>"
        exit 0
    }
    "capture" {
        & $python "tools\capture_evidence.py" capture --category $Category --scenario $Scenario
        exit $LASTEXITCODE
    }
    "evidence" {
        & $python "tools\capture_evidence.py" watch --category $Category --scenario $Scenario --interval $Interval --duration $Duration
        exit $LASTEXITCODE
    }
    "evidence-task" {
        if (-not $Tool) { throw "-Mode evidence-task requires -Tool and -ArgsJson" }
        $taskArgs = @("tools\capture_evidence.py", "task", "--scenario", $Scenario, "--tool", $Tool, "--args", $ArgsJson)
        if ($StartRoom) { $taskArgs += @("--start-room", $StartRoom) }
        & $python @taskArgs
        exit $LASTEXITCODE
    }
}
