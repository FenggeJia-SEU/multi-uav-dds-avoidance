[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)]
    [string]$WindowsIp,
    [ValidateSet("DryRun", "ZeroOutput", "Flight")]
    [string]$Mode = "DryRun",
    [string]$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..\..")),
    [string]$Profile = (Join-Path $PSScriptRoot "fanciswarm_lab.json"),
    [string]$BuildDir = (Join-Path $RepoRoot "out\build\windows-real\Release"),
    [string]$SessionDir = "",
    [switch]$EnableRealOutput,
    [switch]$AllowNonzeroOutput,
    [switch]$AcknowledgeVendorMixedControlRisk
)

$ErrorActionPreference = "Stop"
$modeValue = if ($Mode -eq "Flight") { "flight" } elseif ($Mode -eq "ZeroOutput") { "zero-output" } else { "dry-run" }
if ($Mode -eq "Flight" -and
    (-not $EnableRealOutput -or -not $AllowNonzeroOutput -or
     -not $AcknowledgeVendorMixedControlRisk)) {
    throw "Flight requires -EnableRealOutput, -AllowNonzeroOutput and -AcknowledgeVendorMixedControlRisk after the propeller-off mixed-control test is approved."
}
if ($Mode -eq "DryRun" -and ($EnableRealOutput -or $AllowNonzeroOutput)) {
    throw "Real-output switches cannot be combined with DryRun."
}
if ($Mode -eq "ZeroOutput" -and (-not $EnableRealOutput -or $AllowNonzeroOutput)) {
    throw "ZeroOutput requires -EnableRealOutput and rejects -AllowNonzeroOutput."
}

$tool = Join-Path $RepoRoot "tools\real_uav_deployment.py"
& python $tool validate --profile $Profile
if ($LASTEXITCODE -ne 0) { throw "Deployment profile validation failed." }

if ([string]::IsNullOrWhiteSpace($SessionDir)) {
    $stamp = Get-Date -Format "yyyyMMdd-HHmmss"
    $SessionDir = Join-Path $RepoRoot "out\real-uav\session-$stamp-$modeValue"
}
New-Item -ItemType Directory -Force -Path $SessionDir | Out-Null

$planPath = Join-Path $SessionDir "plan.json"
& python $tool plan --profile $Profile --windows-ip $WindowsIp `
    --repo-root $RepoRoot --build-dir $BuildDir --mode $modeValue |
    Set-Content -Encoding UTF8 $planPath
if ($LASTEXITCODE -ne 0) { throw "Deployment plan rendering failed." }
$plan = Get-Content -Raw $planPath | ConvertFrom-Json

foreach ($pi in $plan.raspberry_pi) {
    if (-not (Test-Connection -ComputerName $pi.raspberry_pi_ip -Count 1 -Quiet)) {
        throw "Raspberry Pi for UAV$($pi.uav_id) is unreachable: $($pi.raspberry_pi_ip)"
    }
}
foreach ($command in $plan.windows) {
    if (-not (Test-Path $command.argv[0])) {
        throw "Missing executable: $($command.argv[0])"
    }
}

$session = [ordered]@{
    schema_version = "real-uav-session/1"
    deployment_name = "fanciswarm-three-uav-lab"
    mode = $modeValue
    started_at = (Get-Date).ToString("o")
    windows_ip = $WindowsIp
    profile_sha256 = $plan.profile_sha256
    real_output_enabled = [bool]$EnableRealOutput
    nonzero_output_enabled = [bool]$AllowNonzeroOutput
    acknowledged_vendor_mixed_control_risk = [bool]$AcknowledgeVendorMixedControlRisk
    status = "running"
}
$sessionPath = Join-Path $SessionDir "session.json"
$session | ConvertTo-Json -Depth 5 | Set-Content -Encoding UTF8 $sessionPath

function Start-LoggedProcess {
    param([object]$Command)
    $stdout = Join-Path $SessionDir "$($Command.name).out.log"
    $stderr = Join-Path $SessionDir "$($Command.name).err.log"
    $arguments = @($Command.argv | Select-Object -Skip 1 | ForEach-Object {
        $value = [string]$_
        if ($value -match '[\s"]') {
            '"' + $value.Replace('"', '\"') + '"'
        } else {
            $value
        }
    })
    Write-Host "Starting $($Command.name)"
    return Start-Process -FilePath $Command.argv[0] -ArgumentList $arguments `
        -RedirectStandardOutput $stdout -RedirectStandardError $stderr `
        -NoNewWindow -PassThru
}

$processes = @()
$supervisor = $null
try {
    foreach ($prefix in @("bridge-", "avoidance-", "egress-")) {
        foreach ($command in $plan.windows | Where-Object { $_.name.StartsWith($prefix) }) {
            $processes += Start-LoggedProcess $command
        }
        Start-Sleep -Milliseconds 500
    }
    $supervisorCommand = $plan.windows | Where-Object { $_.name -eq "supervisor" }
    $supervisor = Start-LoggedProcess $supervisorCommand
    $processes += $supervisor
    Wait-Process -Id $supervisor.Id
    $supervisor.Refresh()
    if ($supervisor.ExitCode -ne 0) {
        throw "Supervisor exited with code $($supervisor.ExitCode)."
    }
    $session.status = "runtime-complete-awaiting-pi-logs-and-verification"
}
catch {
    $session.status = "failed"
    throw
}
finally {
    foreach ($process in $processes) {
        if (-not $process.HasExited) {
            Stop-Process -Id $process.Id -ErrorAction SilentlyContinue
            Wait-Process -Id $process.Id -Timeout 5 -ErrorAction SilentlyContinue
        }
    }
    $session.completed_at = (Get-Date).ToString("o")
    $session | ConvertTo-Json -Depth 5 | Set-Content -Encoding UTF8 $sessionPath
}

Write-Host "Runtime complete. Copy pi-uav1.log, pi-uav2.log and pi-uav3.log into:"
Write-Host $SessionDir
Write-Host "Then verify with:"
Write-Host "python $tool verify-evidence --profile $Profile --session-dir $SessionDir --mode $modeValue"
