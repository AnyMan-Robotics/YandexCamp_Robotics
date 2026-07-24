#requires -Version 5.1

[CmdletBinding()]
param(
    [string]$GfsxIp = "192.168.2.156",
    [string]$RoverIp = "192.168.2.17",
    [int]$TunnelPort = 18089,
    [int]$UnityWaitSeconds = 300
)

$ErrorActionPreference = "Stop"

$gfsxTarget = "pi@$GfsxIp"
$roverTarget = "robomarvel@$RoverIp"
$unityHealthUrl = "http://127.0.0.1:8088/api/m2m/health"

function Write-Step {
    param([string]$Text)

    Write-Host ""
    Write-Host "==================================================" -ForegroundColor DarkCyan
    Write-Host $Text -ForegroundColor Cyan
    Write-Host "==================================================" -ForegroundColor DarkCyan
}

function Invoke-RemoteBash {
    param(
        [string]$Target,
        [string]$Script,
        [switch]$Capture,
        [switch]$Tty
    )

    $normalized = $Script -replace "`r`n", "`n"
    $bytes = [System.Text.Encoding]::UTF8.GetBytes($normalized)
    $encoded = [Convert]::ToBase64String($bytes)

    # Do not pass a multiline script through `bash -lc "..."`: Windows
    # OpenSSH can remove the inner quotes and turn every line into a positional
    # argument. Decode to a unique temporary file and execute that file.
    $remoteCommand = (
        'tmp=/tmp/start_m2m_$$.sh; ' +
        'printf %s {0} | base64 -d > $tmp; ' +
        'bash $tmp; rc=$?; rm -f $tmp; exit $rc'
    ) -f $encoded

    $sshArguments = @(
        "-o", "ConnectTimeout=10",
        "-o", "ServerAliveInterval=15",
        "-o", "ServerAliveCountMax=4"
    )

    if ($Tty) {
        $sshArguments += "-tt"
    }

    $sshArguments += $Target
    $sshArguments += $remoteCommand

    # Windows PowerShell 5.1 wraps native stderr (including the harmless
    # "Connection closed" SSH message) in ErrorRecord objects. With the global
    # Stop preference that becomes a terminating exception before LASTEXITCODE
    # can be checked, so use Continue only around the native process.
    $previousErrorActionPreference = $ErrorActionPreference
    $output = $null
    $exitCode = 0

    try {
        $ErrorActionPreference = "Continue"

        if ($Capture) {
            $output = & ssh.exe @sshArguments 2>&1
        }
        else {
            & ssh.exe @sshArguments
        }

        $exitCode = $LASTEXITCODE
    }
    finally {
        $ErrorActionPreference = $previousErrorActionPreference
    }

    if ($Capture) {
        $text = ($output | ForEach-Object { "$_" }) -join `
            [Environment]::NewLine

        if ($exitCode -ne 0) {
            throw "SSH command failed for ${Target}:`n$text"
        }

        return $text
    }

    if ($exitCode -ne 0) {
        throw "SSH command failed for $Target (exit code $exitCode)."
    }
}

function Test-TcpPort {
    param(
        [string]$Computer,
        [int]$Port,
        [int]$TimeoutMilliseconds = 2000
    )

    $client = New-Object System.Net.Sockets.TcpClient

    try {
        $result = $client.BeginConnect(
            $Computer,
            $Port,
            $null,
            $null
        )

        if (-not $result.AsyncWaitHandle.WaitOne($TimeoutMilliseconds)) {
            return $false
        }

        $client.EndConnect($result)
        return $true
    }
    catch {
        return $false
    }
    finally {
        $client.Dispose()
    }
}

function Wait-TcpPort {
    param(
        [string]$Computer,
        [int]$Port,
        [int]$TimeoutSeconds = 40
    )

    $deadline = [DateTime]::UtcNow.AddSeconds($TimeoutSeconds)

    while ([DateTime]::UtcNow -lt $deadline) {
        if (Test-TcpPort -Computer $Computer -Port $Port) {
            return
        }

        Start-Sleep -Seconds 2
    }

    throw "Port ${Computer}:${Port} did not become available."
}

function Get-UnityHealth {
    try {
        return Invoke-RestMethod `
            -Uri $unityHealthUrl `
            -Method Get `
            -TimeoutSec 4
    }
    catch {
        return $null
    }
}

function Wait-Unity {
    param([int]$TimeoutSeconds)

    $deadline = [DateTime]::UtcNow.AddSeconds($TimeoutSeconds)

    while ([DateTime]::UtcNow -lt $deadline) {
        $health = Get-UnityHealth

        if (
            $null -ne $health -and
            $health.ok -eq $true -and
            $health.ros_connected -eq $true -and
            $health.sensors_fresh -eq $true -and
            $health.emergency_stop -eq $false
        ) {
            Write-Host "Unity and GFS-X are ready." -ForegroundColor Green
            return
        }

        Write-Host (
            "Waiting for Unity Play and fresh GFS-X sensors..."
        ) -ForegroundColor Yellow

        Start-Sleep -Seconds 3
    }

    throw "Unity did not become ready in $TimeoutSeconds seconds."
}

function Remove-LocalTunnel {
    param(
        [string]$ForwardSpec,
        [string]$Target
    )

    $processes = Get-CimInstance Win32_Process `
        -Filter "Name='ssh.exe'" `
        -ErrorAction SilentlyContinue |
        Where-Object {
            $_.CommandLine -like "*$ForwardSpec*" -and
            $_.CommandLine -like "*$Target*"
        }

    foreach ($process in $processes) {
        Write-Host (
            "Stopping old tunnel PID=$($process.ProcessId)"
        ) -ForegroundColor Yellow

        Stop-Process -Id $process.ProcessId -Force
    }
}

function Start-TunnelWindow {
    param(
        [string]$Gateway,
        [int]$Port
    )

    $forwardSpec = "${Gateway}:${Port}:127.0.0.1:8088"

    Remove-LocalTunnel `
        -ForwardSpec $forwardSpec `
        -Target $roverTarget

    $tunnelCommand = (
        "& ssh.exe -NT " +
        "-o ServerAliveInterval=15 " +
        "-o ServerAliveCountMax=4 " +
        "-o TCPKeepAlive=yes " +
        "-o ExitOnForwardFailure=yes " +
        "-R '$forwardSpec' " +
        "'$roverTarget'"
    )

    $commandBytes = [System.Text.Encoding]::Unicode.GetBytes(
        $tunnelCommand
    )
    $encodedCommand = [Convert]::ToBase64String($commandBytes)

    Start-Process `
        -FilePath "powershell.exe" `
        -ArgumentList @(
            "-NoExit",
            "-EncodedCommand",
            $encodedCommand
        ) |
        Out-Null

    Write-Host "SSH tunnel window opened." -ForegroundColor Green
    Write-Host (
        "If requested, enter the rover SSH password in that window."
    ) -ForegroundColor Yellow

    Read-Host "After the tunnel is connected, press Enter here"
}

if (-not (Get-Command ssh.exe -ErrorAction SilentlyContinue)) {
    throw "ssh.exe was not found in Windows PATH."
}

Write-Step "1. Start GFS-X ROS server"

$gfsxStartup = @'
set -e

cd ~/anyman
./start_robot_team2.sh

echo
echo "Checking ROS topics..."

docker exec xiao_ros_brain bash -lc \
  'source /opt/ros/noetic/setup.bash &&
   rostopic list'

docker exec xiao_ros_brain bash -lc \
  'source /opt/ros/noetic/setup.bash &&
   timeout 12 rostopic echo -n 1 /sensor/data'

ss -ltn | grep ':10000'
'@

Invoke-RemoteBash `
    -Target $gfsxTarget `
    -Script $gfsxStartup `
    -Tty

Write-Host "GFS-X ROS server is running." -ForegroundColor Green

Write-Step "2. Start or reuse GFS-X camera"

if (Test-TcpPort -Computer $GfsxIp -Port 8080) {
    Write-Host (
        "GFS-X camera already listens on ${GfsxIp}:8080."
    ) -ForegroundColor Green
}
else {
    $cameraStartup = @'
set -e

cd ~/anyman

pkill -f '[c]amera_stream_team2.py' 2>/dev/null || true

nohup ./camera_stream_team2.sh \
  >/tmp/camera_stream_team2.log \
  2>&1 \
  </dev/null &

echo "Camera process started."
'@

    Invoke-RemoteBash `
        -Target $gfsxTarget `
        -Script $cameraStartup `
        -Tty

    try {
        Wait-TcpPort `
            -Computer $GfsxIp `
            -Port 8080 `
            -TimeoutSeconds 40
    }
    catch {
        $cameraLog = @'
cat /tmp/camera_stream_team2.log 2>/dev/null || true
'@

        Invoke-RemoteBash `
            -Target $gfsxTarget `
            -Script $cameraLog `
            -Tty

        throw
    }

    Write-Host "GFS-X camera is running." -ForegroundColor Green
}

Write-Step "3. Start rover Docker container and clean stale tunnel"

$roverPreparation = @"
set -e

if docker inspect ros >/dev/null 2>&1; then
    docker start ros >/dev/null 2>&1 || true
else
    cd /home/robomarvel/robomarvel
    docker compose up -d
fi

gateway=`$(docker inspect ros \
  --format '{{range .NetworkSettings.Networks}}{{.Gateway}}{{end}}')

if [ -z "`$gateway" ]; then
    echo "Docker gateway was not found." >&2
    exit 1
fi

if ss -ltn | grep -q ':$TunnelPort'; then
    sudo fuser -k $TunnelPort/tcp || true
fi

echo "__DOCKER_GATEWAY__=`$gateway"
"@

$roverOutput = Invoke-RemoteBash `
    -Target $roverTarget `
    -Script $roverPreparation `
    -Capture `
    -Tty

Write-Host $roverOutput

$gatewayMatch = [regex]::Match(
    $roverOutput,
    "__DOCKER_GATEWAY__=((?:\d{1,3}\.){3}\d{1,3})"
)

if (-not $gatewayMatch.Success) {
    throw "Docker gateway was not found in rover output."
}

$dockerGateway = $gatewayMatch.Groups[1].Value

Write-Host (
    "Rover Docker gateway: $dockerGateway"
) -ForegroundColor Green

Write-Step "4. Wait for Unity and YOLO"

Write-Host "Start these manually now:" -ForegroundColor Yellow
Write-Host "1. yolo_vision_node(1).py"
Write-Host "2. Unity scene RealRobotInference"
Write-Host "3. Press Play in Unity"
Write-Host ""
Write-Host (
    "This script does not launch Unity or YOLO."
) -ForegroundColor Yellow

Wait-Unity -TimeoutSeconds $UnityWaitSeconds

Write-Step "5. Open reverse SSH tunnel"

Start-TunnelWindow `
    -Gateway $dockerGateway `
    -Port $TunnelPort

Write-Step "6. Verify tunnel, rover camera and configuration"

$preflight = @'
set -e

expected_url='__EXPECTED_URL__'

actual_url=$(docker exec ros bash -lc \
  "sed -n 's/^UNITY_API_URL=//p' \
   /src/rover_m2m/yandex-cloud.env | tail -n 1 | tr -d '\r'")

actual_url=${actual_url%/}

if [ "$actual_url" != "$expected_url" ]; then
    echo "Wrong UNITY_API_URL." >&2
    echo "Expected: $expected_url" >&2
    echo "Actual:   $actual_url" >&2
    exit 1
fi

docker exec ros curl \
  --fail \
  --max-time 5 \
  "__HEALTH_URL__"

echo

docker exec ros curl \
  --fail \
  --max-time 20 \
  --output /tmp/m2m-rover-camera.jpg \
  http://127.0.0.1:8091/api/camera/snapshot.jpg

docker exec ros python3 -c '
path = "/tmp/m2m-rover-camera.jpg"
size = __import__("os").path.getsize(path)
header = open(path, "rb").read(3)
if header != b"\xff\xd8\xff":
    raise SystemExit("Not a valid JPEG (bad header): " + repr(header))
print(f"{path}: JPEG image, {size} bytes")
'

docker exec ros python3 \
  /src/rover_m2m/rover_dispatcher.py \
  --help >/dev/null

echo "Preflight completed."
'@

$expectedUnityApiUrl = (
    "http://${dockerGateway}:${TunnelPort}/api/m2m"
)

$preflight = $preflight.Replace(
    "__EXPECTED_URL__",
    $expectedUnityApiUrl
).Replace(
    "__HEALTH_URL__",
    "$expectedUnityApiUrl/health"
)

Invoke-RemoteBash `
    -Target $roverTarget `
    -Script $preflight `
    -Tty

Write-Step "7. Confirm M2M handoff"

Write-Host "Before continuing, verify:" -ForegroundColor Yellow
Write-Host "- RoboMarvel is stopped near the ball."
Write-Host "- The ball is visible in the rover camera."
Write-Host "- Unity is in Play mode."
Write-Host "- YOLO is running."
Write-Host "- GFS-X is initially raised above the floor."
Write-Host "- Emergency stop is available."

$confirmation = Read-Host "Type SEND to continue"

if ($confirmation -cne "SEND") {
    Write-Host "Cancelled." -ForegroundColor Yellow
    exit 0
}

Write-Step "8. Rover photo -> Yandex AI -> JSON -> Unity -> GFS-X"

$handoff = @'
set -e

docker exec ros bash -lc \
  'source /opt/ros/jazzy/setup.bash &&
   source /src/install/setup.bash &&
   python3 /src/rover_m2m/search_and_handoff.py \
     --env-file /src/rover_m2m/yandex-cloud.env'
'@

Invoke-RemoteBash `
    -Target $roverTarget `
    -Script $handoff `
    -Tty

Write-Host ""
Write-Host "M2M chain completed successfully." -ForegroundColor Green
Write-Host "Keep the tunnel PowerShell window open." -ForegroundColor Yellow
