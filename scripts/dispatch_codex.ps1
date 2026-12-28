[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)]
    [ValidateSet('L1-low', 'L1-med', 'L2-med', 'L3-med', 'L3-high', 'L4-med', 'L4-high')]
    [string]$Tier,

    [Parameter(Mandatory = $false)]
    [ValidateSet('readonly', 'execute')]
    [string]$Mode = 'readonly',

    [Parameter(Mandatory = $false)]
    [string]$TaskFile = '',

    [Parameter(Mandatory = $false)]
    [string]$Prompt = '',

    [Parameter(Mandatory = $false)]
    [string[]]$AddDir = @(),

    [Parameter(Mandatory = $false)]
    [switch]$AllowNetwork,

    [Parameter(Mandatory = $false)]
    [switch]$ResumeLast,

    [Parameter(Mandatory = $false)]
    [string]$LastMessageFile = '',

    [Parameter(Mandatory = $false)]
    [string]$JsonLogFile = ''
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

# Force UTF-8 (no BOM) on PowerShell 5.1 stdin/stdout pipes to prevent Chinese mojibake.
$utf8NoBom = [System.Text.UTF8Encoding]::new($false)
[Console]::InputEncoding = $utf8NoBom
[Console]::OutputEncoding = $utf8NoBom
$OutputEncoding = $utf8NoBom

$tierMap = @{
    'L1-low'  = @{ Model = 'gpt-6.2-sol'; Effort = 'low' }
    'L1-med'  = @{ Model = 'gpt-6.2-sol'; Effort = 'low' }
    'L2-med'  = @{ Model = 'gpt-6.1-sol'; Effort = 'medium' }
    'L3-med'  = @{ Model = 'gpt-6.2-sol'; Effort = 'medium' }
    'L3-high' = @{ Model = 'gpt-6.2-sol'; Effort = 'high' }
    'L4-med'  = @{ Model = 'gpt-6.3-astra'; Effort = 'medium' }
    'L4-high' = @{ Model = 'gpt-6.3-astra'; Effort = 'high' }
}

# Load CODEX_LB_API_KEY in-memory from User/Machine environment if missing in current shell (never print/persist).
if ([string]::IsNullOrEmpty($env:CODEX_LB_API_KEY)) {
    $lbKey = [Environment]::GetEnvironmentVariable('CODEX_LB_API_KEY', 'User')
    if ([string]::IsNullOrEmpty($lbKey)) {
        $lbKey = [Environment]::GetEnvironmentVariable('CODEX_LB_API_KEY', 'Machine')
    }
    if (-not [string]::IsNullOrEmpty($lbKey)) {
        $env:CODEX_LB_API_KEY = $lbKey
    }
    $lbKey = $null
}

$selected = $tierMap[$Tier]
$repoDir = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$invokeScript = 'C:\Users\MSI\.gemini\config\skills\codex-worker\scripts\invoke_codex.ps1'

if (-not (Test-Path $invokeScript)) {
    throw "Missing codex-worker dispatcher: $invokeScript"
}
if (-not $TaskFile -and -not $Prompt) {
    throw 'Provide -TaskFile and/or -Prompt.'
}
if ($Mode -eq 'readonly' -and $AllowNetwork) {
    throw '-AllowNetwork is only valid when -Mode execute is set.'
}

$params = @{
    RepoDir         = $repoDir
    Mode            = $Mode
    Model           = $selected.Model
    ReasoningEffort = $selected.Effort
}

if ($TaskFile) { $params.TaskFile = $TaskFile }
if ($Prompt) { $params.Prompt = $Prompt }
if ($AddDir.Count -gt 0) { $params.AddDir = $AddDir }
if ($AllowNetwork) { $params.AllowNetwork = $true }
if ($ResumeLast) {
    $params.ResumeLast = $true
} else {
    $params.Ephemeral = $true
}
if ($LastMessageFile) { $params.LastMessageFile = $LastMessageFile }
if ($JsonLogFile) { $params.JsonLogFile = $JsonLogFile }

Write-Host "[dispatch_codex] tier=$Tier model=$($selected.Model) effort=$($selected.Effort) mode=$Mode ephemeral=$(-not $ResumeLast.IsPresent)"
& $invokeScript @params
exit $LASTEXITCODE
