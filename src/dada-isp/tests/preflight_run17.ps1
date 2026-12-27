# Dada Run 17. Isolate startup after the combined boot lost its SSH connection.
# Never submit frames. Only use with the matching Run 17 collector.
param([ValidateSet('Icp0','Icp1','Both','Config')][string]$Stage = 'Icp0')
$ErrorActionPreference = 'Stop'
if ($env:COMPUTERNAME -ne 'DADA-WOA') { throw 'Expected DADA-WOA' }
$root = 'C:\ProgramData\Dada\Isp'
$col = Join-Path $PSScriptRoot 'dada_isp_collector.exe'
$diag = Join-Path $root 'snapshot_diag.txt'
$version = (Get-PnpDeviceProperty -InstanceId 'ROOT\DEVGEN\DADAISP' -KeyName DEVPKEY_Device_DriverVersion).Data
if ($version -ne '26.12.22.17') { throw "Unexpected ISP version $version" }
if (!(Test-Path -LiteralPath $col)) { throw "Collector missing at $col" }
$trace = Join-Path $PSScriptRoot ('preflight-{0}-{1}-{2}.log' -f $Stage,(Get-Date -Format 'yyyyMMdd-HHmmss'),$PID)
function Write-IspTrace([string]$Message) {
    $line = '{0:o} {1}' -f [DateTime]::UtcNow,$Message
    Write-Host $line
    $bytes = [Text.Encoding]::UTF8.GetBytes($line + [Environment]::NewLine)
    $file = [IO.File]::Open($trace,[IO.FileMode]::Append,[IO.FileAccess]::Write,[IO.FileShare]::Read)
    try {
        $file.Write($bytes,0,$bytes.Length)
        $file.Flush($true)
    } finally { $file.Dispose() }
}
function Invoke-IspCheck([string[]]$CommandArgs) {
    if ($CommandArgs[0] -eq 'shutdown') {
        try { Write-IspTrace "BEGIN $CommandArgs" } catch { Write-Warning 'Could not log shutdown start' }
    } else { Write-IspTrace "BEGIN $CommandArgs" }
    $raw = (& $col @CommandArgs | Out-String)
    $code = $LASTEXITCODE
    Write-IspTrace "END $CommandArgs rc=$code $raw"
    $result = $raw | ConvertFrom-Json
    if ($code -ne 0 -or $result.op -ne $CommandArgs[0]) { throw "Collector failed on $CommandArgs" }
    if ($result.op -in @('boot-icp','shutdown')) {
        if ($result.overallStatus -ne '0x00000000') { throw "Core operation failed on $CommandArgs" }
    } elseif ($result.op -ne 'snapshot' -and $result.ntStatus -ne '0x00000000') {
        throw "Command failed on $CommandArgs"
    }
    return $result
}
function Test-IcpAddress([string]$Address, [long]$Bytes) {
    if ($Address -notmatch '^0x[0-9a-f]{8,16}$') { throw "Bad address $Address" }
    $pa = [Convert]::ToInt64($Address.Substring(2),16)
    if ($pa -lt 2684354560 -or $pa -gt (3758096384 - $Bytes)) { throw "Outside ICP window $Address" }
    return $pa
}
$warnings = @()
try {
    $ids = switch ($Stage) {
        'Icp0' { '0' }
        'Icp1' { '1' }
        default { '0'; '1' }
    }
    foreach ($id in $ids) {
        $boot = Invoke-IspCheck @('boot-icp',$id)
        $core = $boot.cores."icp$id"
        if ($core.booted -ne 1 -or $core.icpInitResp -ne '0x00000001' -or $core.pfaultInfo -ne '0x00000000') {
            throw 'Core did not initialize cleanly'
        }
        $base = Test-IcpAddress $core.qtblIova 0x200000
        if ((Test-IcpAddress $core.sharedMemIova 0xB0000) -ne ($base + 0x140000)) { throw 'Unexpected HFI layout' }
        if ($core.sfrMessage -match 'DMI_STATUS') { $warnings += "DMI timeout on PAS $($core.pasId)" }
        $ping = Invoke-IspCheck @('ping',$id)
        if ($ping.core -ne [int]$id -or $ping.initDoneError -ne '0x00000000') { throw "Failed ping on ICP$id" }
    }
    if ($Stage -ne 'Config') {
        Write-IspTrace "Boot and ping passed for $Stage"
        if ($warnings.Count) { Write-Warning ($warnings -join ', '); exit 2 }
        return
    }
    $before = (Get-Item -LiteralPath $diag -ErrorAction SilentlyContinue).LastWriteTimeUtc
    $snap = Invoke-IspCheck @('snapshot')
    if ((Get-Item -LiteralPath $diag).LastWriteTimeUtc -eq $before) { throw 'Stale snapshot' }
    $text = Get-Content -LiteralPath $diag -Raw
    Write-IspTrace $text
    if ($snap.smmuIcpRouteFound -ne 1 -or $snap.smmuIfeRouteFound -ne 1 -or
        $snap.dadaSmmu.ready -ne 1 -or $snap.dadaSmmu.errorCount -ne 0) { throw 'Check SMMU routing' }
    if ($text -notmatch 'icp1TransDiff=00000000\b' -or $text -notmatch 'nrtErr=00000000/') { throw 'NRT state invalid' }
    if ($text -notmatch 'nrtQosDiff=00000000\b' -or $text -notmatch 'qos=00000000/') { $warnings += 'Inspect secure QoS' }
    foreach ($engine in 'ofe-frame','ipe-frame') {
        $cfg = Invoke-IspCheck @($engine,'wide','cfgonly')
        if ($cfg.configRc -ne '0x00000000' -or $cfg.configErrType -ne '0x00000000' -or
            $cfg.frameAckType -ne '0x00000000') { throw "Unexpected CONFIG_IO response on $engine" }
        $addresses = if ($engine -eq 'ofe-frame') { $cfg.rawPhys,$cfg.nv12Phys } else { $cfg.inPhys,$cfg.outPhys }
        foreach ($address in $addresses) { $null = Test-IcpAddress $address 1 }
        if ($cfg.debugLog -match 'DMI_STATUS') { $warnings += "DMI timeout seen in $engine log" }
    }
} finally {
    $target = if ($Stage -in 'Both','Config') { 'both' } else { $ids }
    $null = Invoke-IspCheck @('shutdown',$target)
}
Write-Host 'CONFIG_IO passed. No frames submitted.'
if ($warnings.Count) { Write-Warning ($warnings -join ', '); exit 2 }
