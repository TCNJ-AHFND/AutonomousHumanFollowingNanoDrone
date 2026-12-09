# Shares the Olimex ARM-USB-TINY-H with WSL so tools/flash_nanocockpit.sh can use it.
# Run in an administrator PowerShell, with the programmer plugged in:
#   powershell -ExecutionPolicy Bypass -File tools\attach_jtag.ps1
# Needs usbipd-win:  winget install --exact dorssel.usbipd-win
# Re-run it after unplugging the programmer or restarting WSL.

$ErrorActionPreference = "Stop"
if (-not (Get-Command usbipd -ErrorAction SilentlyContinue)) {
    Write-Error "usbipd is not installed. Run:  winget install --exact dorssel.usbipd-win  (then open a new PowerShell)"
}

$line = usbipd list | Select-String -Pattern '^\s*(\S+)\s+15ba:002a\s' | Select-Object -First 1
if (-not $line) {
    Write-Error "Olimex ARM-USB-TINY-H (USB ID 15ba:002a) not found. Is it plugged in? Output of 'usbipd list':`n$(usbipd list | Out-String)"
}
$busid = $line.Matches[0].Groups[1].Value
Write-Host "Found the Olimex programmer at bus ID $busid"

# Keep WSL running so it can receive the device.
Start-Process wsl.exe -ArgumentList "-d", "Ubuntu", "--", "sleep", "60" -WindowStyle Hidden

usbipd bind --busid $busid
if ($LASTEXITCODE -ne 0) {
    Write-Host "Plain bind failed; retrying with --force (Windows releases its driver for the device)"
    usbipd bind --force --busid $busid
}
usbipd attach --wsl --busid $busid
if ($LASTEXITCODE -ne 0) { Write-Error "Attaching to WSL failed. See the output above." }
Write-Host "Attached. In Ubuntu, run:  bash tools/flash_nanocockpit.sh"
