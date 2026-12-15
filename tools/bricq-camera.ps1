function Invoke-BricqCamera {
    param([ValidateSet('on','setup')][string]$Action='on', [string]$UsbAddress='10.12.194.1')
    $transport = @('-4')
    $address = 'bricq.local'
    if (Test-BricqUsb -UsbAddress $UsbAddress) {
        $transport += @('-o',"HostName=$UsbAddress")
        $address = $UsbAddress
    }
    if ($Action -eq 'setup') {
        $check = 'id -nG | grep -qw video && (command -v rpicam-jpeg || command -v rpicam-still || command -v libcamera-jpeg || command -v libcamera-still)'
        & ssh @transport bricq $check
        if ($LASTEXITCODE -eq 0) { Write-Host 'Camera tools and video group present.'; return }
        if ($LASTEXITCODE -eq 255) { throw 'Could not reach the Pi.' }
        $setup = 'set -e; if ! id -nG bricq | grep -qw video; then sudo usermod -aG video bricq; fi; if ! (command -v rpicam-jpeg || command -v rpicam-still || command -v libcamera-jpeg || command -v libcamera-still); then sudo apt-get update; sudo apt-get install -y --no-install-recommends rpicam-apps-lite; fi'
        & ssh @transport -t stepanek@bricq.local $setup
        if ($LASTEXITCODE -ne 0) { throw 'Camera setup failed. Check the Pi admin login and package output.' }
        return
    }
    $opened = $false
    & ssh @transport -tt bricq 'bricq camera' | ForEach-Object {
        $line = $_.Trim()
        Write-Host $line
        if (-not $opened -and $line -match '^Camera page: http://bricq\.local:5000/#([a-f0-9]{12})$') {
            $opened = $true
            Start-Process -FilePath ("http://{0}:5000/#{1}" -f $address, $Matches[1])
        }
    }
    if (-not $opened) { throw 'Camera page did not start. Stop active modes and check that the new firmware is installed.' }
}
