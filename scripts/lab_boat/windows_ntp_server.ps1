# 把这台 Windows 电脑设成船上 Jetson 的时间服务器（Jetson 没有 RTC 电池、没有外网，开机时钟会回到旧日期）。
# 用法：右键"以管理员身份运行 PowerShell"，执行  powershell -ExecutionPolicy Bypass -File <本文件路径>
# 撤销：powershell -ExecutionPolicy Bypass -File <本文件路径> -Undo
param([switch]$Undo)
$ErrorActionPreference = 'Stop'

$principal = New-Object Security.Principal.WindowsPrincipal([Security.Principal.WindowsIdentity]::GetCurrent())
if (-not $principal.IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)) {
    Write-Host '需要管理员权限：请右键"以管理员身份运行"PowerShell 后再执行本脚本。' -ForegroundColor Red
    exit 1
}

$ntpServer = 'HKLM:\SYSTEM\CurrentControlSet\Services\W32Time\TimeProviders\NtpServer'
$config = 'HKLM:\SYSTEM\CurrentControlSet\Services\W32Time\Config'
$ruleName = 'USV Jetson NTP (UDP 123)'

if ($Undo) {
    # Windows 默认值：不对外提供时间、AnnounceFlags 10、本地时钟离散度 10 秒。
    Set-ItemProperty $ntpServer -Name Enabled -Value 0
    Set-ItemProperty $config -Name AnnounceFlags -Value 10
    Set-ItemProperty $config -Name LocalClockDispersion -Value 10
    Get-NetFirewallRule -DisplayName $ruleName -ErrorAction SilentlyContinue | Remove-NetFirewallRule
    Restart-Service w32time -ErrorAction SilentlyContinue
    Write-Host '已撤销：不再对外提供时间，防火墙规则已删除。'
    exit 0
}

# NTP server on; AnnounceFlags 5 = always a reliable time source, so it answers with a valid
# stratum even when this PC itself has no internet time; dispersion 0 keeps the root distance
# small enough for systemd-timesyncd (it rejects servers whose root distance is too large).
Set-ItemProperty $ntpServer -Name Enabled -Value 1
Set-ItemProperty $config -Name AnnounceFlags -Value 5
Set-ItemProperty $config -Name LocalClockDispersion -Value 0
Set-Service w32time -StartupType Automatic
Restart-Service w32time -ErrorAction SilentlyContinue
if ((Get-Service w32time).Status -ne 'Running') { Start-Service w32time }
w32tm /config /update | Out-Null

if (-not (Get-NetFirewallRule -DisplayName $ruleName -ErrorAction SilentlyContinue)) {
    New-NetFirewallRule -DisplayName $ruleName -Direction Inbound -Protocol UDP -LocalPort 123 -Action Allow -Profile Any | Out-Null
}

Write-Host '已设为时间服务器（UDP 123 已放行）。当前状态：'
w32tm /query /configuration | Select-String -Pattern 'NtpServer|Enabled|AnnounceFlags'
Write-Host ('本机时间 ' + (Get-Date -Format 'yyyy-MM-dd HH:mm:ss') + '：Jetson 会对到这个时间，请先确认它是对的。')
