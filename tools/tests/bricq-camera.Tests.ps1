BeforeAll {
    . "$PSScriptRoot\..\bricq-push.ps1"
    . "$PSScriptRoot\..\bricq-camera.ps1"
}
Describe 'BRICQ camera' {
    BeforeEach {
        Mock Test-BricqUsb { return $false }
        Mock Start-Process {}
        Mock ssh {
            $global:LASTEXITCODE = 0
            'Camera page: http://bricq.local:5000/#0123456789ab'
        }
    }
    It 'opens the paired Wi-Fi page' {
        Invoke-BricqCamera
        Should -Invoke Start-Process -Times 1 -ParameterFilter { $FilePath -eq 'http://bricq.local:5000/#0123456789ab' }
    }
    It 'opens the paired USB page' {
        Mock Test-BricqUsb { return $true }
        Invoke-BricqCamera
        Should -Invoke Start-Process -Times 1 -ParameterFilter { $FilePath -eq 'http://10.12.194.1:5000/#0123456789ab' }
    }
    It 'skips privileged setup when ready' {
        Invoke-BricqCamera -Action setup
        Should -Invoke ssh -Times 1 -Exactly
        Should -Invoke Start-Process -Times 0
    }
}
