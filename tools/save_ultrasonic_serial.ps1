param(
  [string]$PortName = "COM3",
  [int]$BaudRate = 115200
)

$ErrorActionPreference = "Stop"

$projectRoot = Split-Path -Parent $PSScriptRoot
$logDir = Join-Path $projectRoot "logs"
New-Item -ItemType Directory -Force -Path $logDir | Out-Null

$timestamp = Get-Date -Format "yyyyMMdd_HHmmss"
$outputFile = Join-Path $logDir "ultrasonic_values_$timestamp.csv"

$serial = [System.IO.Ports.SerialPort]::new($PortName, $BaudRate)
$serial.ReadTimeout = 1000
$serial.NewLine = "`n"

Write-Host "Saving ultrasonic data from $PortName at $BaudRate baud"
Write-Host "Output file: $outputFile"
Write-Host "Press Ctrl+C to stop."

$wroteHeader = $false

try {
  $serial.Open()

  while ($true) {
    try {
      $line = $serial.ReadLine().Trim()
    } catch [System.TimeoutException] {
      continue
    }

    Write-Host $line

    if ($line -eq "ms,front_cm,left_cm,right_cm") {
      if (-not $wroteHeader) {
        $line | Out-File -FilePath $outputFile -Encoding ascii
        $wroteHeader = $true
      }
      continue
    }

    if ($line -match "^\d+,\d+(\.\d+)?,\d+(\.\d+)?,\d+(\.\d+)?$") {
      if (-not $wroteHeader) {
        "ms,front_cm,left_cm,right_cm" | Out-File -FilePath $outputFile -Encoding ascii
        $wroteHeader = $true
      }

      $line | Out-File -FilePath $outputFile -Append -Encoding ascii
    }
  }
} finally {
  if ($serial.IsOpen) {
    $serial.Close()
  }

  Write-Host "Saved to $outputFile"
}
