# Windows PowerShell 5.1. Use SSH to launch or find the paired music page.
function Open-BricqPlayer {
    param([string[]]$Transport, [string]$Address)
    $opened = $false
    & ssh @Transport -tt bricq 'bricq music web' | ForEach-Object {
        $line = $_.Trim()
        Write-Host $line
        if (-not $opened -and $line -match '^Music page: http://bricq\.local:5000/player#([a-f0-9]{10})$') {
            $opened = $true
            Start-Process -FilePath ("http://{0}:5000/player#{1}" -f $Address, $Matches[1])
        }
    }
    if ($LASTEXITCODE -ne 0 -and -not $opened) { throw 'Music page did not start. Check the Pi connection and firmware.' }
}
function Invoke-MusicTransport {
    param([string]$Program, [string[]]$Arguments)
    & $Program @Arguments
    if ($LASTEXITCODE -ne 0) { throw "$Program failed ($LASTEXITCODE)" }
}

function Invoke-BricqMusic {
    param([string]$Action='on', [string]$Song, [string]$UsbAddress='10.12.194.1')
    $transport = @('-4')
    $address = 'bricq.local'
    if (Test-BricqUsb -UsbAddress $UsbAddress) {
        $transport += @('-o',"HostName=$UsbAddress")
        $address = $UsbAddress
    }
    if ($Action -eq 'web') {
        Open-BricqPlayer -Transport $transport -Address $address
        return
    }
    if ($Action -eq 'setup') {
        $admin = 'stepanek@bricq.local'
        if ($Song) {
            if ($Song -notmatch '^[a-z_][a-z0-9_-]*@[a-zA-Z0-9.-]+$') { throw 'Expected user@host' }
            $admin = $Song
        }
        $file = 'bricq-audio-' + [guid]::NewGuid().ToString('N') + '.py'
        Invoke-MusicTransport scp ($transport + @("$PSScriptRoot\setup-audio.py", ("${admin}:" + $file)))
        Invoke-MusicTransport ssh ($transport + @('-t',$admin,"sudo python3 ./$file && rm -f ./$file"))
        return
    }
    if ($Action -notin @('on','play','upload')) { $Song = $Action; $Action = 'play' }
    if (-not $Song) {
        Add-Type -AssemblyName System.Windows.Forms
        $picker = New-Object System.Windows.Forms.OpenFileDialog
        $picker.Filter = 'Songs|*.mp3;*.wav;*.flac;*.ogg;*.m4a'
        try {
            if ($picker.ShowDialog() -ne 'OK') { return }
            $Song = $picker.FileName
        } finally { $picker.Dispose() }
    }
    $item = Get-Item -LiteralPath $Song -ErrorAction Stop
    if ($item.PSIsContainer -or $item.Length -eq 0 -or $item.Name.StartsWith('.') -or
        $item.Extension -notin @('.mp3','.wav','.flac','.ogg','.m4a')) { throw 'Select a nonempty audio file.' }
    $bytes = [Text.Encoding]::UTF8.GetBytes($item.Name)
    if ($bytes.Length -gt 255) { throw 'Shorten the song name.' }
    $encoded = [Convert]::ToBase64String($bytes)
    $uid = [guid]::NewGuid().ToString('N')
    $mode = if ($Action -eq 'upload') { 'upload' } else { 'play' }
    $dir = '.local/share/bricq/music'
    $helper = '.local/share/bricq/current/firmware/modes/music.py'
    Invoke-MusicTransport ssh ($transport + @('bricq',"test -f $helper && mkdir -p $dir || { echo 'Install the new BRICQ firmware first'; exit 1; }"))
    Invoke-MusicTransport scp ($transport + @($item.FullName, "bricq:$dir/.$uid.part"))
    Invoke-MusicTransport ssh ($transport + @('-t','bricq',"python3 $helper --receive $uid $encoded $mode"))
}
