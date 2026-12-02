# Creates a desktop shortcut "IMU Record" that runs start.bat with the app icon.
$root = $PSScriptRoot
$desk = [Environment]::GetFolderPath("Desktop")
$s = (New-Object -ComObject WScript.Shell).CreateShortcut((Join-Path $desk "IMU Record.lnk"))
$s.TargetPath = Join-Path $root "start.bat"
$s.WorkingDirectory = $root
$s.IconLocation = (Join-Path $root "host\static\favicon.ico") + ",0"
$s.Description = "Start the IMU Wireless server and open the recording GUI"
$s.Save()
Write-Host "Shortcut created on the desktop: IMU Record"
