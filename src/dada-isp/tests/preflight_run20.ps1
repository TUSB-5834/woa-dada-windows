# Run 20/26 preflight. HostCheck validates locally after CONFIG_IO. Exit 2 indicates firmware warnings.
param(
    [ValidateSet('Icp0','Icp1','Both','Config','HostCheck')][string]$Stage = 'Icp0',
    [string]$ExpectedVersion = '26.12.25.32',
    [string]$CollectorSha256 = ''
)
$ErrorActionPreference = 'Stop'
if ($env:COMPUTERNAME -ne 'DADA-WOA') { throw 'Expected DADA-WOA' }
$root = 'C:\ProgramData\Dada\Isp'
$col = Join-Path $PSScriptRoot 'dada_isp_collector.exe'
$diag = Join-Path $root 'snapshot_diag.txt'
$version = (Get-PnpDeviceProperty -InstanceId 'ROOT\DEVGEN\DADAISP' -KeyName DEVPKEY_Device_DriverVersion).Data
if ($version -ne $ExpectedVersion) { throw "Unexpected ISP version $version (expected $ExpectedVersion)" }
if (!(Test-Path -LiteralPath $col)) { throw "Collector missing at $col" }
if ($CollectorSha256 -and (Get-FileHash -Algorithm SHA256 -LiteralPath $col).Hash -ne $CollectorSha256) { throw 'Collector mismatch' }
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
    if (($CommandArgs -join ' ') -notmatch '^(?:(?:boot-icp|ping) [01]|shutdown (?:[01]|both)|snapshot|(?:ofe|ipe)-frame wide cfgonly|ofe-frame wide cfgonly dryrun)$') {
        throw 'Command outside CONFIG_IO diagnostic scope'
    }
    if ($CommandArgs[0] -eq 'shutdown') {
        try { Write-IspTrace "BEGIN $CommandArgs" } catch { Write-Warning 'Could not log shutdown start' }
    } else { Write-IspTrace "BEGIN $CommandArgs" }
    $localCheck = ($Stage -eq 'HostCheck' -and ($CommandArgs -join ' ') -eq 'ofe-frame wide cfgonly dryrun')
    if (!$localCheck -and $CommandArgs[0] -like '*-frame' -and ($CommandArgs.Count -ne 3 -or $CommandArgs[2] -ne 'cfgonly')) {
        throw 'Only CONFIG_IO allowed'
    }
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
function Read-FreshTrace([string]$Path, $Previous) {
    $item = Get-Item -LiteralPath $Path
    if (!$item.Length -or $item.LastWriteTimeUtc -eq $Previous) { throw "Empty or stale file $Path" }
    return [IO.File]::ReadAllText($Path)
}
function Test-IspSnapshot([string]$Phase) {
    $before = (Get-Item -LiteralPath $diag -ErrorAction SilentlyContinue).LastWriteTimeUtc
    $snap = Invoke-IspCheck @('snapshot')
    $text = Read-FreshTrace $diag $before
    Write-IspTrace "SNAP $Phase $text"
    if ($snap.smmuIcpRouteFound -ne 1 -or $snap.smmuIfeRouteFound -ne 1 -or
        $snap.dadaSmmu.ready -ne 1 -or $snap.dadaSmmu.errorCount -ne 0) { throw 'Check SMMU routing' }
    if ($text -notmatch '\bicp1Trans=untouched\b' -or $text -notmatch '\bnrtErr=00000000/00000000\b' -or
        $text -notmatch '\bgfsr=00000000\b') { throw 'Invalid NRT or global fault state' }
    # This script expects the Run 18 route to CB0. A missing bank read gives all zeros.
    if ($text -notmatch '\bs2cr1800=00000000\b' -or $text -notmatch '\bcb0=(?!00000000/|ffffffff/)[0-9a-f]{8}/' -or
        $text -notmatch '\bfsr=([0-9a-f]{8})\b') { throw 'CB0 unavailable or route changed' }
    $rawFsr = [Convert]::ToUInt32($Matches[1],16)
    # Linux arm-smmu.h ARM_SMMU_CB_FSR_FAULT excludes FORMAT [10:9].
    $fault = [long]$rawFsr -band 3221225982
    Write-IspTrace ('CB0 {0} raw={1:x8} format={2} fault={3:x8}' -f $Phase,$rawFsr,(($rawFsr -shr 9) -band 3),$fault)
    if ($fault) { throw "CB0 fault at $Phase" }
    if ($text -notmatch '\bnrtQosDiff=00000000\b' -or $text -notmatch '\bqos=00000000/') {
        $script:warnings += "Check QoS at $Phase"
    }
}
function Test-FirmwareLog([string]$Engine, [string]$Path, $Previous) {
    $body = Read-FreshTrace $Path $Previous
    Write-IspTrace "FW $Engine $body"
    $prefix = if ($Engine -eq 'ipe-frame') { 'HFI_IPEBPS_CMD_OPCODE_IPE' } else { 'HFI_OFE_CMD_OPCODE' }
    if ($body -notmatch ($prefix + '_CONFIG_IO[^\r\n]+errorType 0 \(CAMERAICP_SUCCESS\)') -or
        $body -match 'FRAME_PROCESS') { throw "Unexpected firmware trace for $Engine" }
    $patterns = [ordered]@{DMI='DMI_STATUS polling timed out'; IPCLite='synx_ipclite_init\('; SYNX='SYNX ERROR'; DJManager='DJManager_Initialize\(\): error'}
    foreach ($k in $patterns.Keys) {
        $count = [regex]::Matches($body,$patterns[$k]).Count
        Write-IspTrace "COUNT $Engine $k=$count"
        if ($count) { $script:warnings += "$Engine $k=$count" }
    }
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
        if ($ping.core -ne [int]$id -or $ping.initDoneError -ne '0x00000000' -or
            $ping.pingReplyType -ne '0x00020006' -or $ping.echoClientData -ne '0x4441444149535031') { throw "Failed ping on ICP$id" }
    }
    if ($Stage -notin 'Config','HostCheck') {
        Write-IspTrace "Boot and ping passed for $Stage"
        if ($warnings.Count) { Write-Warning ($warnings -join ', '); exit 2 }
        return
    }
    Test-IspSnapshot 'before-config'
    foreach ($engine in 'ofe-frame','ipe-frame') {
        $fw = Join-Path $root ($engine.Substring(0,3) + '_dbg.log')
        $previous = (Get-Item -LiteralPath $fw -ErrorAction SilentlyContinue).LastWriteTimeUtc
        $hostOnly = $engine -eq 'ofe-frame' -and $Stage -eq 'HostCheck'
        $cfgArgs = @($engine,'wide','cfgonly')
        if ($hostOnly) { $cfgArgs += 'dryrun' }
        $cfg = Invoke-IspCheck $cfgArgs
        if ($hostOnly -and ($cfg.hostValidated -ne 1 -or $cfg.step -ne 5)) { throw 'Missing host validation' }
        $expectedFlags = if ($hostOnly) { '0x00000007' } elseif ($engine -eq 'ofe-frame') { '0x00000003' } else { '0x0000000a' }
        $destroy = if ($engine -eq 'ofe-frame') { '0x0402000a' } else { '0x0102000a' }
        if ($cfg.reqFlags -ne $expectedFlags -or $cfg.destroyAckType -ne $destroy -or
            $cfg.destroyErrType -ne '0x00000000' -or $cfg.logSavedOk -ne 1 -or
            $cfg.width -ne 2560 -or $cfg.height -ne 1920) { throw "Unexpected flags, size, log or destroy response on $engine" }
        if ($cfg.frameErrType -ne '0x00000000' -or $cfg.frameResult -ne '0x00000000') { throw 'Unexpected frame result' }
        if ($cfg.configRc -ne '0x00000000' -or $cfg.configErrType -ne '0x00000000' -or
            $cfg.frameAckType -ne '0x00000000') { throw "Unexpected CONFIG_IO response on $engine" }
        $addresses = if ($engine -eq 'ofe-frame') { $cfg.rawPhys,$cfg.nv12Phys } else { $cfg.inPhys,$cfg.outPhys }
        foreach ($address in $addresses) { $null = Test-IcpAddress $address 1 }
        Test-FirmwareLog $engine $fw $previous
        Test-IspSnapshot "after-$engine"
    }
} finally {
    $target = if ($Stage -in 'Both','Config','HostCheck') { 'both' } else { $ids }
    $null = Invoke-IspCheck @('shutdown',$target)
}
Write-Host "$Stage passed. No frames submitted."
if ($warnings.Count) { Write-Warning ($warnings -join ', '); exit 2 }
