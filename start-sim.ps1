param([string]$AirSimExe = 'D:\AirSim\AirSimNH\WindowsNoEditor\AirSimNH\Binaries\Win64\AirSimNH.exe')
$ErrorActionPreference = 'Stop'
$app = Get-Item -LiteralPath $AirSimExe
$tcp = [Net.Sockets.TcpClient]::new()
try {
    $tcp.Connect('127.0.0.1', 41451)
    Write-Output 'AirSim is already running. The driving console requires Car mode.'
    exit 0
} catch [Net.Sockets.SocketException] {
    # Launch only when the simulator port is free.
} finally { $tcp.Dispose() }
Write-Output 'Choose Yes in the AirSim vehicle dialog to launch Car mode.'
Start-Process -FilePath $app.FullName -WorkingDirectory $app.DirectoryName -WindowStyle Normal -ArgumentList @(
    '-windowed','-ResX=854','-ResY=480','-ForceRes','-nosplash','-NoSound','-NoHMD','-ExecCmds="t.MaxFPS 30"'
)
