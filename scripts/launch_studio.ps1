[CmdletBinding()]
param(
    [ValidateSet('mock', 'x5')]
    [string]$Mode = 'mock',
    [ValidateRange(1, 65535)]
    [int]$Port = 8080,
    [ValidateNotNullOrEmpty()]
    [string]$X5Host = '192.168.1.130',
    [ValidateNotNullOrEmpty()]
    [string]$X5User = 'sunrise',
    [ValidateNotNullOrEmpty()]
    [string]$X5RepoDir = '~/EdgeVision-Pocket',
    [switch]$NoBrowser,
    [switch]$AutoReconnect,
    [ValidateRange(1, 10)]
    [int]$MaxRetries = 5,
    [ValidateRange(1, 30)]
    [int]$RetryDelaySeconds = 3
)

$ErrorActionPreference = 'Stop'

function Quote-WindowsArgument([string]$Value) {
    # ProcessStartInfo.ArgumentList is unavailable in Windows PowerShell 5.1.
    $escaped = $Value -replace '(\\*)"', '$1$1\"' -replace '(\\+)$', '$1$1'
    return '"' + $escaped + '"'
}

function Quote-RemoteArgument([string]$Value) {
    return "'" + $Value.Replace("'", "'\''") + "'"
}

function Test-StudioReady([string]$Url, [string]$ExpectedMode) {
    $response = $null
    try {
        $request = [System.Net.HttpWebRequest]::Create(($Url + 'api/status'))
        $request.Proxy = $null
        $request.Timeout = 1000
        $request.ReadWriteTimeout = 1000
        $response = $request.GetResponse()
        $reader = New-Object System.IO.StreamReader($response.GetResponseStream())
        try {
            $status = ConvertFrom-Json -InputObject $reader.ReadToEnd()
            return $status.mode -eq $ExpectedMode -and $status.live_state -eq 'STANDBY'
        } finally {
            $reader.Dispose()
        }
    } catch [System.Net.WebException] {
        return $false
    } finally {
        if ($null -ne $response) { $response.Dispose() }
    }
}

$repo = Split-Path -Parent $PSScriptRoot
$url = "http://localhost:$Port/"
$probeUrl = "http://127.0.0.1:$Port/"
$start = New-Object System.Diagnostics.ProcessStartInfo
$start.WorkingDirectory = $repo
$start.UseShellExecute = $false

if ($Mode -eq 'mock') {
    $start.FileName = (Get-Command python -CommandType Application | Select-Object -First 1).Source
    $childArgs = @('-B', 'web/server.py', '--mode', 'mock', '--standby', '--port', "$Port")
} else {
    $start.FileName = (Get-Command ssh -CommandType Application | Select-Object -First 1).Source
    $start.RedirectStandardInput = $true
    $start.RedirectStandardOutput = $true
    $remoteDir = Quote-RemoteArgument $X5RepoDir
    if ($X5RepoDir -eq '~') {
        $remoteDir = '"$HOME"'
    } elseif ($X5RepoDir.StartsWith('~/')) {
        $remoteDir = '"$HOME"/' + (Quote-RemoteArgument $X5RepoDir.Substring(2))
    }

    # Send a stop line over the existing SSH session. EOF also stops the
    # server if the local process or tunnel disappears.
    $remoteScript = @'
if ! cd -- {0}; then exit 1; fi
server=
watcher=
cleanup() {{
    if [ -n "$watcher" ]; then kill "$watcher" 2>/dev/null; fi
    if [ -n "$server" ]; then
        kill -TERM "$server" 2>/dev/null
        wait "$server"
    fi
    echo "STUDIO_REMOTE_CLEANUP_OK"
}}
trap cleanup 0
trap 'exit 0' HUP INT TERM
python3 -u web/server.py --mode x5 --standby --port {1} --bridge ./build/pocket_studio_bridge --record-dir ./records </dev/null &
server=$!
parent=$$
exec 3<&0
(
    IFS= read -r stop <&3
    kill -TERM "$parent" 2>/dev/null
) &
watcher=$!
wait "$server"
rc=$?
server=
exit "$rc"
'@
    $remoteScript = ($remoteScript -f $remoteDir, $Port) -replace '\r\n', [string][char]10
    $destination = '{0}@{1}' -f $X5User, $X5Host
    $forward = '{0}:127.0.0.1:{0}' -f $Port
    $childArgs = @('-T', '-o', 'ExitOnForwardFailure=yes', '-o', 'ServerAliveInterval=15',
        '-o', 'ServerAliveCountMax=4', '-L', $forward, '--', $destination,
        ('sh -c ' + (Quote-RemoteArgument $remoteScript)))
}

$start.Arguments = ($childArgs | ForEach-Object { Quote-WindowsArgument $_ }) -join ' '
function Invoke-StudioSession([bool]$OpenBrowser) {
    $child = New-Object System.Diagnostics.Process
    $child.StartInfo = $start
    $started = $false
    try {
        $started = $child.Start()
        if (-not $started) { throw 'Could not start Studio.' }
        Write-Host "Waiting for Pocket Studio ($Mode) at $url"
        $deadline = [DateTime]::UtcNow.AddSeconds(60)
        while (-not (Test-StudioReady $probeUrl $Mode)) {
            if ($child.WaitForExit(200)) {
                return @{ Code = $child.ExitCode; Ready = $false; Failure = "Studio process exited before startup (exit $($child.ExitCode))." }
            }
            if ([DateTime]::UtcNow -ge $deadline) {
                throw "Timed out waiting for Pocket Studio at $url"
            }
        }
        if ($child.HasExited) {
            return @{ Code = $child.ExitCode; Ready = $false; Failure = "Studio process exited (exit $($child.ExitCode))." }
        }
        if ($OpenBrowser) { Start-Process $url }
        Write-Host "Pocket Studio is in standby at $url. Press Ctrl+C to stop."
        while (-not $child.WaitForExit(200)) {}
        $failure = $null
        if ($child.ExitCode -ne 0) { $failure = "Studio process exited (exit $($child.ExitCode))." }
        return @{ Code = $child.ExitCode; Ready = $true; Failure = $failure }
    } finally {
        try {
            if ($started -and -not $child.HasExited) {
                if ($Mode -eq 'x5') {
                    try {
                        $child.StandardInput.WriteLine('stop')
                        $child.StandardInput.Close()
                    } catch [System.IO.IOException] {
                        # The SSH session is already closing.
                    }
                    if (-not $child.WaitForExit(20000)) {
                        Write-Warning 'Timed out waiting for remote Pocket Studio shutdown acknowledgement.'
                    } else {
                        $out = $child.StandardOutput.ReadToEnd()
                        if ($out -notmatch 'STUDIO_REMOTE_CLEANUP_OK') {
                            Write-Warning 'Remote Pocket Studio cleanup acknowledgement was not received.'
                        }
                    }
                } else {
                    try {
                        $stopReq = [System.Net.HttpWebRequest]::Create(($probeUrl + 'api/live/stop'))
                        $stopReq.Method = 'POST'
                        $stopReq.Proxy = $null
                        $stopReq.Timeout = 1500
                        $stopReq.ContentLength = 0
                        $stopResp = $stopReq.GetResponse()
                        $stopResp.Dispose()
                    } catch {
                        # Best-effort graceful stop before terminating mock process.
                    }
                    [void]$child.WaitForExit(2000)
                }
                if (-not $child.HasExited) {
                    $child.Kill()
                    [void]$child.WaitForExit(5000)
                }
            }
        } finally {
            $child.Dispose()
        }
    }
}

$openBrowser = -not $NoBrowser
for ($retries = 0; ; $retries++) {
    $result = Invoke-StudioSession $openBrowser
    if ($result.Ready) { $openBrowser = $false }
    if (-not $result.Failure) { break }
    if (-not $AutoReconnect -or $Mode -ne 'x5' -or $result.Code -ne 255 -or $retries -ge $MaxRetries) {
        throw $result.Failure
    }
    $attempt = $retries + 1
    Write-Host "SSH exited 255. Reconnecting in ${RetryDelaySeconds}s ($attempt/$MaxRetries)."
    Start-Sleep -Seconds $RetryDelaySeconds
}
