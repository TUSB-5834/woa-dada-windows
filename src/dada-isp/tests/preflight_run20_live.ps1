# Run 20/30 live staged ISP preflight, version guard updated to 26.12.25.42.
# Stages (run one per Windows boot, strictly in this order; stop at the first failure):
#   Icp0 / Icp1 / Both : boot + ping only
#   Config             : both cores, CONFIG_IO only (ofe/ipe cfgonly)
#   OfeDryrun          : ICP1 OFE FRAME_PROCESS with skip_pass=1 (no HW/CDM DMA)
#   OfeLive            : ICP1 OFE FRAME_PROCESS, real OFE HW + CDM (RAW10 -> NV12)
#   IpeLive            : ICP0 IPE0 FRAME_PROCESS, real IPE HW + CDM (NV12 -> NV12)
# Every command is traced and flushed to disk BEFORE it runs, so a hard reset still leaves the
# last BEGIN line in preflight-<Stage>-*.log. Exit 2 = passed with firmware warnings.
param(
    [ValidateSet('Icp0','Icp1','Both','Config','OfeDryrun','OfeLive','IpeLive')][string]$Stage = 'Icp0',
    [string]$ExpectedVersion = '26.12.25.42'
)
$ErrorActionPreference = 'Stop'
if ($env:COMPUTERNAME -ne 'DADA-WOA') { throw 'Expected DADA-WOA' }
$root = 'C:\ProgramData\Dada\Isp'
$col = Join-Path $PSScriptRoot 'dada_isp_collector.exe'
$diag = Join-Path $root 'snapshot_diag.txt'
$version = (Get-PnpDeviceProperty -InstanceId 'ROOT\DEVGEN\DADAISP' -KeyName DEVPKEY_Device_DriverVersion).Data
if ($version -ne $ExpectedVersion) { throw "Unexpected ISP version $version (expected $ExpectedVersion)" }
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

$allowed = '^(?:(?:boot-icp|ping) [01]|shutdown (?:[01]|both)|snapshot|(?:ofe|ipe)-frame wide cfgonly|ofe-frame wide(?: (?:dryrun|noconv21|nodemosaic|disp|stripe256))*|ipe-frame wide)$'
function Invoke-IspCheck([string[]]$CommandArgs, [switch]$AllowFail) {
    $joined = $CommandArgs -join ' '
    if ($joined -notmatch $allowed) { throw "Command outside Run 19 scope: $joined" }
    Write-IspTrace "BEGIN $joined"
    $raw = (& $col @CommandArgs | Out-String)
    $code = $LASTEXITCODE
    Write-IspTrace "END $joined rc=$code $raw"
    $result = $raw | ConvertFrom-Json
    if ($code -ne 0 -or $result.op -ne $CommandArgs[0]) { throw "Collector failed on $joined" }
    if ($AllowFail) { return $result }
    if ($result.op -in @('boot-icp','shutdown')) {
        if ($result.overallStatus -ne '0x00000000') { throw "Core operation failed on $joined" }
    } elseif ($result.op -ne 'snapshot' -and $result.ntStatus -ne '0x00000000') {
        throw "Command failed on $joined (ntStatus=$($result.ntStatus) step=$($result.step))"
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
function Test-Cb0Fault([string]$Text, [string]$Phase) {
    if ($Text -notmatch '\bfsr=([0-9a-f]{8})\b') { throw "No CB0 FSR at $Phase" }
    $rawFsr = [Convert]::ToUInt32($Matches[1],16)
    # Linux arm-smmu.h ARM_SMMU_CB_FSR_FAULT excludes FORMAT [10:9].
    $fault = [long]$rawFsr -band 3221225982
    Write-IspTrace ('CB0 {0} raw={1:x8} format={2} fault={3:x8}' -f $Phase,$rawFsr,(($rawFsr -shr 9) -band 3),$fault)
    if ($fault) { throw "CB0 fault at $Phase" }
}
# Bus-off baseline (before boot-icp and after shutdown): Run 19 writes "busActive=0 ..." lines.
function Test-IspBaseline([string]$Phase) {
    $before = (Get-Item -LiteralPath $diag -ErrorAction SilentlyContinue).LastWriteTimeUtc
    $snap = Invoke-IspCheck @('snapshot')
    $text = Read-FreshTrace $diag $before
    Write-IspTrace "BASE $Phase $text"
    # The camera SMMU route is programmed by boot-icp (EnsureSmmuCameraConfigured runs from
    # IcpBusAcquireLocked), so it is legitimately absent at the pre-boot baseline and must
    # only be required after a boot/shutdown round.
    if ($snap.dadaSmmu.ready -ne 1 -or $snap.dadaSmmu.errorCount -ne 0) {
        throw "Check SMMU runtime at $Phase"
    }
    if ($Phase -eq 'post-shutdown' -and $snap.smmuIcpRouteFound -ne 1) {
        throw "Check SMMU routing at $Phase"
    }
    if ($text -notmatch '\bbusActive=0\b' -or $text -notmatch '\bgfsr=00000000\b' -or
        $text -notmatch '\bicp1Trans=untouched\b') { throw "Unexpected baseline at $Phase" }
    Test-Cb0Fault $text $Phase
}
function Test-IspSnapshot([string]$Phase) {
    $before = (Get-Item -LiteralPath $diag -ErrorAction SilentlyContinue).LastWriteTimeUtc
    $snap = Invoke-IspCheck @('snapshot')
    $text = Read-FreshTrace $diag $before
    Write-IspTrace "SNAP $Phase $text"
    if ($snap.smmuIcpRouteFound -ne 1 -or $snap.smmuIfeRouteFound -ne 1 -or
        $snap.dadaSmmu.ready -ne 1 -or $snap.dadaSmmu.errorCount -ne 0) { throw 'Check SMMU routing' }
    if ($text -notmatch '\bicp1Trans=untouched\b' -or $text -notmatch '\bnrtErr=00000000/00000000\b' -or
        $text -notmatch '\bgfsr=00000000\b') { throw "Invalid NRT or global fault state at $Phase" }
    if ($text -notmatch '\bs2cr1800=00000000\b' -or $text -notmatch '\bcb0=(?!00000000/|ffffffff/)[0-9a-f]{8}/') {
        throw 'CB0 unavailable or route changed'
    }
    Test-Cb0Fault $text $Phase
    if ($text -notmatch '\bnrtQosDiff=00000000\b' -or $text -notmatch '\bqos=00000000/') {
        $script:warnings += "Check QoS at $Phase"
    }
}
function Get-FwLog([string]$Engine) { Join-Path $root ($Engine.Substring(0,3) + '_dbg.log') }
function Test-FirmwareLog([string]$Engine, [string]$Path, $Previous, [switch]$Frame) {
    $body = Read-FreshTrace $Path $Previous
    Write-IspTrace "FW $Engine $body"
    $prefix = if ($Engine -eq 'ipe-frame') { 'HFI_IPEBPS_CMD_OPCODE_IPE' } else { 'HFI_OFE_CMD_OPCODE' }
    if ($body -notmatch ($prefix + '_CONFIG_IO[^\r\n]+errorType 0 \(CAMERAICP_SUCCESS\)')) {
        throw "CONFIG_IO not confirmed in $Engine firmware log"
    }
    if ($Frame) {
        if ($body -notmatch 'FRAME_PROCESS[^\r\n]+errorType 0 \(CAMERAICP_SUCCESS\)') {
            throw "FRAME_PROCESS not confirmed in $Engine firmware log"
        }
    } elseif ($body -match 'FRAME_PROCESS') { throw "Unexpected FRAME_PROCESS in $Engine log" }
    $patterns = [ordered]@{
        DMI='DMI_STATUS polling timed out'; IPCLite='synx_ipclite_init\('; SYNX='SYNX ERROR'
        DJManager='DJManager_Initialize\(\): error'; MemRegion='MEM_REGIONS command invalid'
        MemMap='mapping failed|overlaps with'; Violation='violation'
    }
    foreach ($k in $patterns.Keys) {
        $count = [regex]::Matches($body,$patterns[$k]).Count
        Write-IspTrace "COUNT $Engine $k=$count"
        if ($count -and $k -in 'MemRegion','MemMap','Violation') { throw "$Engine $k=$count" }
        if ($count) { $script:warnings += "$Engine $k=$count" }
    }
}
function Invoke-Boot([string]$Id) {
    $boot = Invoke-IspCheck @('boot-icp',$Id)
    $core = $boot.cores."icp$Id"
    if ($core.booted -ne 1 -or $core.icpInitResp -ne '0x00000001' -or $core.pfaultInfo -ne '0x00000000') {
        throw "ICP$Id did not initialize cleanly"
    }
    $base = Test-IcpAddress $core.qtblIova 0x200000
    if ((Test-IcpAddress $core.sharedMemIova 0xB0000) -ne ($base + 0x140000)) { throw 'Unexpected HFI layout' }
    if ($core.sfrMessage -match 'DMI_STATUS') { $script:warnings += "DMI timeout on PAS $($core.pasId)" }
    $ping = Invoke-IspCheck @('ping',$Id)
    if ($ping.core -ne [int]$Id -or $ping.initDoneError -ne '0x00000000' -or
        $ping.pingReplyType -ne '0x00020006' -or $ping.echoClientData -ne '0x4441444149535031') { throw "Failed ping on ICP$Id" }
}

$warnings = @()
$ids = switch ($Stage) {
    'Icp0'      { @('0') }
    'Icp1'      { @('1') }
    'OfeDryrun' { @('1') }
    'OfeLive'   { @('1') }
    'IpeLive'   { @('0') }
    default     { @('0','1') }
}
Test-IspBaseline 'pre-boot'
$booted = $false
try {
    foreach ($id in $ids) { Invoke-Boot $id }
    $booted = $true
    switch ($Stage) {
        { $_ -in 'Icp0','Icp1','Both' } {
            Write-IspTrace "Boot and ping passed for $Stage"
        }
        'Config' {
            Test-IspSnapshot 'before-config'
            foreach ($engine in 'ofe-frame','ipe-frame') {
                $fw = Get-FwLog $engine
                $previous = (Get-Item -LiteralPath $fw -ErrorAction SilentlyContinue).LastWriteTimeUtc
                $cfg = Invoke-IspCheck @($engine,'wide','cfgonly')
                if ($cfg.configRc -ne '0x00000000' -or $cfg.configErrType -ne '0x00000000' -or
                    $cfg.frameAckType -ne '0x00000000' -or $cfg.destroyErrType -ne '0x00000000' -or
                    $cfg.logSavedOk -ne 1) { throw "Unexpected CONFIG_IO response on $engine" }
                $addresses = if ($engine -eq 'ofe-frame') { $cfg.rawPhys,$cfg.nv12Phys } else { $cfg.inPhys,$cfg.outPhys }
                foreach ($address in $addresses) { $null = Test-IcpAddress $address 1 }
                Test-FirmwareLog $engine $fw $previous
                Test-IspSnapshot "after-$engine"
            }
        }
        { $_ -in 'OfeDryrun','OfeLive','IpeLive' } {
            $engine = if ($Stage -eq 'IpeLive') { 'ipe-frame' } else { 'ofe-frame' }
            $args2 = if ($Stage -eq 'OfeDryrun') { @($engine,'wide','dryrun') } else { @($engine,'wide') }
            Test-IspSnapshot "before-$Stage"
            $fw = Get-FwLog $engine
            $previous = (Get-Item -LiteralPath $fw -ErrorAction SilentlyContinue).LastWriteTimeUtc
            $fr = Invoke-IspCheck $args2 -AllowFail
            Write-IspTrace ("FRAME {0} nt={1} step={2} ack={3} err={4} res={5} nzY={6} nzUV={7}" -f
                $Stage,$fr.ntStatus,$fr.step,$fr.frameAckType,$fr.frameErrType,$fr.frameResult,$fr.nonZeroY,$fr.nonZeroUV)
            if ($fr.ntStatus -ne '0x00000000' -or $fr.frameErrType -ne '0x00000000' -or
                $fr.frameResult -ne '0x00000000' -or $fr.destroyErrType -ne '0x00000000') {
                throw "FRAME_PROCESS failed on $Stage"
            }
            $addresses = if ($engine -eq 'ofe-frame') { $fr.rawPhys,$fr.nv12Phys } else { $fr.inPhys,$fr.outPhys }
            foreach ($address in $addresses) { $null = Test-IcpAddress $address 1 }
            if ($Stage -ne 'OfeDryrun' -and $fr.nonZeroY -eq 0) { throw "No output pixels written on $Stage" }
            Test-FirmwareLog $engine $fw $previous -Frame
            Test-IspSnapshot "after-$Stage"
        }
    }
} finally {
    $target = if ($ids.Count -gt 1) { 'both' } else { $ids[0] }
    $null = Invoke-IspCheck @('shutdown',$target)
}
if ($booted) { Test-IspBaseline 'post-shutdown' }
Write-Host "Run 19 stage $Stage passed."
if ($warnings.Count) { Write-Warning ($warnings -join ', '); exit 2 }
