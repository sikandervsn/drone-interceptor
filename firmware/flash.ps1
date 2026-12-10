# Reflash the flight controller over USB DFU.
# If the board is running this firmware, opening its COM port at 1200 baud reboots it into DFU,
# so no buttons are needed. Otherwise hold BOOT0, tap RESET, release BOOT0.
param([string]$Port = 'COM3')
$cli = 'C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe'
$elf = Join-Path $PSScriptRoot 'build\drone_fc.elf'

if ([System.IO.Ports.SerialPort]::GetPortNames() -contains $Port) {
  try { $p = New-Object System.IO.Ports.SerialPort $Port, 1200; $p.Open(); Start-Sleep -Milliseconds 200; $p.Close() } catch { Write-Host "Could not open $Port (is the Arduino IDE using it?)" }
}
$deadline = (Get-Date).AddSeconds(60)
while ((Get-Date) -lt $deadline) {
  if (Get-PnpDevice -PresentOnly -ErrorAction SilentlyContinue | Where-Object { $_.InstanceId -match 'VID_0483&PID_DF11' }) {
    & $cli -c port=USB1 -d $elf -v -s 0x08000000
    exit $LASTEXITCODE
  }
  Start-Sleep -Milliseconds 300
}
Write-Host 'No DFU device found. Hold BOOT0, tap RESET, release BOOT0, then run again.'
exit 1
