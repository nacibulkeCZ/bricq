BeforeAll {
    . "$PSScriptRoot\..\bricq-push.ps1"
    . "$PSScriptRoot\..\bricq-music.ps1"
}
Describe 'BRICQ music' {
    BeforeEach {
        Mock Test-BricqUsb { return $false }
        Mock Invoke-MusicTransport {}
    }
    It 'uploads using an opaque temporary path and encoded song name' {
        $song = Join-Path $TestDrive 'song & dance.mp3'
        Set-Content -LiteralPath $song -Value 'audio'
        Invoke-BricqMusic -Action upload -Song $song
        Should -Invoke Invoke-MusicTransport -Times 1 -ParameterFilter {
            $Program -eq 'scp' -and $Arguments[-1] -match 'music/\.[0-9a-f]{32}\.part$'
        }
        Should -Invoke Invoke-MusicTransport -Times 1 -ParameterFilter {
            $Program -eq 'ssh' -and $Arguments[-1] -match '--receive .* upload$' -and $Arguments[-1] -notmatch 'dance'
        }
    }
    It 'uses the USB address for the browser when available' {
        Mock Test-BricqUsb { return $true }
        Mock Open-BricqPlayer {}
        Invoke-BricqMusic -Action web
        Should -Invoke Open-BricqPlayer -Times 1 -ParameterFilter { $Address -eq '10.12.194.1' }
        Should -Invoke Invoke-MusicTransport -Times 0
    }
    It 'opens the Wi-Fi URL announced by the Pi once' {
        Mock ssh {
            $global:LASTEXITCODE = 0
            'Music page: http://bricq.local:5000/player#0123456789'
            'Music page: http://bricq.local:5000/player#0123456789'
        }
        Mock Start-Process {}
        Invoke-BricqMusic -Action web
        Should -Invoke Start-Process -Times 1 -ParameterFilter { $FilePath -eq 'http://bricq.local:5000/player#0123456789' }
    }
    It 'rejects non-audio files before transfer' {
        $song = Join-Path $TestDrive 'bad.txt'
        Set-Content -LiteralPath $song -Value 'bad'
        { Invoke-BricqMusic -Song $song } | Should -Throw
        Should -Invoke Invoke-MusicTransport -Times 0
    }
}
