# Behavioral tests for bricq push.
# Design: push logic lives in tools/bricq-push.ps1 as named functions. Tests
# mock Invoke-Ssh/Invoke-Scp/Invoke-Tar at the function seam, so native EXE
# invocation is isolated. Pester 5+ compatible.

BeforeAll {
    . (Join-Path $PSScriptRoot '..\bricq-push.ps1')

    $script:fakeRepo = Join-Path $TestDrive 'repo'
    New-Item -ItemType Directory -Path (Join-Path $fakeRepo 'firmware') -Force | Out-Null
    'print("hi")' | Set-Content -Path (Join-Path $fakeRepo 'firmware\app.py')
    '' | Set-Content -Path (Join-Path $fakeRepo 'firmware\requirements.txt')
}

Describe 'Push transport output' {
    It 'returns only a numeric zero when the Pi announces a healthy install' {
        Mock ssh { $global:LASTEXITCODE = 0; 'BRICQ running: local-1b281ccd593d' }
        $result = Invoke-Ssh -Arguments @('bricq', 'bricq install-local test')
        $result | Should -BeOfType ([int])
        $result | Should -Be 0
    }

    It 'preserves a nonzero exit even with progress output' {
        Mock ssh { $global:LASTEXITCODE = 1; 'Restored previous healthy release.' }
        $result = Invoke-Ssh -Arguments @('bricq', 'bricq install-local test')
        $result | Should -BeOfType ([int])
        $result | Should -Be 1
    }

    It 'keeps tar and scp progress out of their return values' {
        Mock tar { $global:LASTEXITCODE = 0; 'packing' }
        Mock scp { $global:LASTEXITCODE = 0; 'uploaded' }
        (Invoke-Tar -Arguments @('test')) | Should -Be 0
        (Invoke-Scp -Arguments @('test')) | Should -Be 0
    }
}

Describe 'Invoke-BricqPush' {
    BeforeEach {
        Mock -CommandName Invoke-Tar -MockWith { 0 }
        Mock -CommandName Invoke-Scp -MockWith { 0 }
        Mock -CommandName Invoke-Ssh -MockWith { 0 }
    }

    Context 'when USB is reachable' {
        BeforeEach {
            # Default Invoke-Ssh mock already returns 0, so Test-BricqUsb reports reachable.
        }

        It 'tars the firmware directory from the repo root' {
            Invoke-BricqPush -UsbAddress '10.12.194.1' -RepoRoot $fakeRepo
            Should -Invoke -CommandName Invoke-Tar -Times 1 -ParameterFilter {
                ($Arguments -join ' ') -match '-C' -and
                ($Arguments -join ' ') -match [regex]::Escape($fakeRepo) -and
                ($Arguments -join ' ') -match '(^|\s)firmware($|\s)'
            }
        }

        It 'uses USB HostName override for scp upload' {
            Invoke-BricqPush -UsbAddress '10.12.194.1' -RepoRoot $fakeRepo
            Should -Invoke -CommandName Invoke-Scp -Times 1 -ParameterFilter {
                ($Arguments -join ' ') -match 'HostName=10\.12\.194\.1'
            }
        }

        It 'uses USB HostName override for the ssh install call' {
            Invoke-BricqPush -UsbAddress '10.12.194.1' -RepoRoot $fakeRepo
            Should -Invoke -CommandName Invoke-Ssh -Times 1 -ParameterFilter {
                ($Arguments -join ' ') -match 'HostName=10\.12\.194\.1' -and
                ($Arguments -join ' ') -match 'install-local'
            }
        }

        It 'invokes install-local with the uploaded tarball path on the Pi' {
            Invoke-BricqPush -UsbAddress '10.12.194.1' -RepoRoot $fakeRepo
            Should -Invoke -CommandName Invoke-Ssh -Times 1 -ParameterFilter {
                ($Arguments -join ' ') -match 'bricq install-local /tmp/bricq-push-'
            }
        }

        It 'removes the uploaded tarball from the Pi after a successful install' {
            Invoke-BricqPush -UsbAddress '10.12.194.1' -RepoRoot $fakeRepo
            Should -Invoke -CommandName Invoke-Ssh -Times 1 -ParameterFilter {
                ($Arguments -join ' ') -match 'install-local .*&& rm -f /tmp/bricq-push-'
            }
        }

        It 'keeps the remote tarball when install-local fails, and reports it' {
            Mock -CommandName Invoke-Ssh -ParameterFilter {
                ($Arguments -join ' ') -match 'install-local'
            } -MockWith { 1 }
            { Invoke-BricqPush -UsbAddress '10.12.194.1' -RepoRoot $fakeRepo } |
                Should -Throw -ExpectedMessage '*Tarball kept at /tmp/bricq-push-*'
        }

        It 'pins every ssh and scp call to IPv4 to avoid broken IPv6 routes' {
            Invoke-BricqPush -UsbAddress '10.12.194.1' -RepoRoot $fakeRepo
            Should -Invoke -CommandName Invoke-Scp -Times 1 -ParameterFilter {
                ($Arguments -join ' ') -match 'AddressFamily=inet'
            }
            Should -Invoke -CommandName Invoke-Ssh -Times 1 -ParameterFilter {
                ($Arguments -join ' ') -match 'install-local' -and
                ($Arguments -join ' ') -match 'AddressFamily=inet'
            }
        }

        It 'aborts the push if tar fails' {
            Mock -CommandName Invoke-Tar -MockWith { 1 }
            { Invoke-BricqPush -UsbAddress '10.12.194.1' -RepoRoot $fakeRepo } | Should -Throw
            Should -Invoke -CommandName Invoke-Scp -Times 0
            Should -Invoke -CommandName Invoke-Ssh -Times 0 -ParameterFilter {
                ($Arguments -join ' ') -match 'install-local'
            }
        }

        It 'aborts if scp fails' {
            Mock -CommandName Invoke-Scp -MockWith { 1 }
            { Invoke-BricqPush -UsbAddress '10.12.194.1' -RepoRoot $fakeRepo } | Should -Throw
            Should -Invoke -CommandName Invoke-Ssh -Times 0 -ParameterFilter {
                ($Arguments -join ' ') -match 'install-local'
            }
        }
    }

    Context 'when USB probe fails' {
        BeforeEach {
            Mock -CommandName Invoke-Ssh -ParameterFilter {
                ($Arguments -join ' ') -match 'ConnectTimeout='
            } -MockWith { 255 }
        }

        It 'does not pass USB HostName override to scp' {
            Invoke-BricqPush -UsbAddress '10.12.194.1' -RepoRoot $fakeRepo
            Should -Invoke -CommandName Invoke-Scp -Times 1 -ParameterFilter {
                -not (($Arguments -join ' ') -match 'HostName=')
            }
        }

        It 'does not pass USB HostName override to the ssh install call' {
            Invoke-BricqPush -UsbAddress '10.12.194.1' -RepoRoot $fakeRepo
            Should -Invoke -CommandName Invoke-Ssh -Times 1 -ParameterFilter {
                ($Arguments -join ' ') -match 'install-local' -and
                -not (($Arguments -join ' ') -match 'HostName=')
            }
        }
    }
}

Describe 'Test-BricqUsb' {
    BeforeEach {
        Mock -CommandName Invoke-Ssh -MockWith { 0 }
    }

    It 'returns true when ssh probe exits 0' {
        Test-BricqUsb -UsbAddress '10.12.194.1' | Should -BeTrue
    }

    It 'returns false when ssh probe exits non-zero' {
        Mock -CommandName Invoke-Ssh -MockWith { 255 }
        Test-BricqUsb -UsbAddress '10.12.194.1' | Should -BeFalse
    }

    It 'passes ConnectTimeout and BatchMode to ssh' {
        Test-BricqUsb -UsbAddress '10.12.194.1' -TimeoutSeconds 3 | Out-Null
        Should -Invoke -CommandName Invoke-Ssh -Times 1 -ParameterFilter {
            ($Arguments -join ' ') -match 'ConnectTimeout=3' -and
            ($Arguments -join ' ') -match 'BatchMode=yes'
        }
    }
}
