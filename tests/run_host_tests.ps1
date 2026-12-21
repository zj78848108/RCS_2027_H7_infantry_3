param(
    [string]$Compiler = 'C:\msys64\ucrt64\bin\gcc.exe',
    [string]$OutputDirectory = ''
)

$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot
if ([string]::IsNullOrWhiteSpace($OutputDirectory)) {
    $OutputDirectory = Join-Path $env:TEMP 'rcs_h7_host_tests'
}
New-Item -ItemType Directory -Path $OutputDirectory -Force | Out-Null

$protocolH7 = Join-Path $projectRoot 'USER/Application/Task/chassis/board_comm_protocol.h'
$protocolF405 = Join-Path (Split-Path -Parent $projectRoot) 'Embedded-Jelly/STM32F405/board_comm_protocol.h'
if (Test-Path -LiteralPath $protocolF405) {
    $h7Hash = (Get-FileHash -Algorithm SHA256 -LiteralPath $protocolH7).Hash
    $f405Hash = (Get-FileHash -Algorithm SHA256 -LiteralPath $protocolF405).Hash
    if ($h7Hash -ne $f405Hash) {
        throw "board_comm_protocol.h differs between H7 and F405 projects"
    }
}

$executable = Join-Path $OutputDirectory 'board_comm_host_test.exe'
& $Compiler '-std=c11' '-pedantic' '-Wall' '-Wextra' '-Werror' `
    '-I' (Join-Path $projectRoot 'USER/Components/Device/Inc') `
    (Join-Path $projectRoot 'USER/Application/Task/chassis/chassis_command.c') `
    (Join-Path $PSScriptRoot 'board_comm_host_test.c') `
    '-lm' '-o' $executable
if ($LASTEXITCODE -ne 0) { throw "host test compilation failed (exit $LASTEXITCODE)" }
& $executable
if ($LASTEXITCODE -ne 0) { throw "host tests failed (exit $LASTEXITCODE)" }
