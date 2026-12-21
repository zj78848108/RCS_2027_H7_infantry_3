param(
    [string]$Compiler = 'C:\MinGW\bin\g++.exe',
    [string]$OutputDirectory = ''
)

$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot
if ([string]::IsNullOrWhiteSpace($OutputDirectory)) {
    $OutputDirectory = Join-Path $PSScriptRoot 'build'
}
$outputDirectory = $OutputDirectory
New-Item -ItemType Directory -Path $outputDirectory -Force | Out-Null

function Build-And-Run([string]$Name, [string[]]$Arguments) {
    $executable = Join-Path $outputDirectory ($Name + '.exe')
    & $Compiler @Arguments '-o' $executable
    if ($LASTEXITCODE -ne 0) { throw "$Name compilation failed (exit $LASTEXITCODE)" }
    & $executable
    if ($LASTEXITCODE -ne 0) { throw "$Name tests failed (exit $LASTEXITCODE)" }
}

$kinematicsSource = Join-Path $projectRoot 'STM32F405/swerve_kinematics.cpp'
Build-And-Run 'swerve_kinematics_test' @(
    '-std=c++11', '-pedantic', '-Wall', '-Wextra', '-Werror',
    $kinematicsSource, (Join-Path $PSScriptRoot 'swerve_kinematics_test.cpp')
)

# Use the real Motor/CONTROL types and the project's BSP headers.
# HAL/RTOS are not linked; the test supplies unrelated module dependencies.
$bspRoot = Join-Path $env:LOCALAPPDATA 'VisualGDB/EmbeddedBSPs/arm-eabi/com.sysprogs.arm.stm32'
if (-not (Test-Path -LiteralPath (Join-Path $bspRoot 'STM32F4xxxx'))) {
    $versionedBspRoot = Join-Path $bspRoot '3.6'
    if (Test-Path -LiteralPath (Join-Path $versionedBspRoot 'STM32F4xxxx')) {
        $bspRoot = $versionedBspRoot
    }
}
$includeDirectories = @(
    (Join-Path $projectRoot 'STM32F405'),
    (Join-Path $bspRoot 'STM32F4xxxx/STM32F4xx_HAL_Driver/Inc'),
    (Join-Path $bspRoot 'STM32F4xxxx/CMSIS_HAL/Device/ST/STM32F4xx/Include'),
    (Join-Path $bspRoot 'STM32F4xxxx/CMSIS_HAL/Include'),
    (Join-Path $bspRoot 'FreeRTOS/Source/CMSIS_RTOS'),
    (Join-Path $bspRoot 'FreeRTOS/Source/Include'),
    (Join-Path $bspRoot 'FreeRTOS/Source/Portable/gcc/ARM_CM3')
)
foreach ($directory in $includeDirectories) {
    if (-not (Test-Path -LiteralPath $directory -PathType Container)) {
        throw "Required BSP include directory missing: $directory"
    }
}
$controlArguments = @(
    '-std=c++11', '-fpermissive', '-ffunction-sections', '-fdata-sections', '-Wno-attributes',
    '-DSTM32F405xx', '-DARM_MATH_CM4'
) + @($includeDirectories | ForEach-Object { '-I' + $_ }) + @(
    (Join-Path $projectRoot 'STM32F405/control.cpp'),
    (Join-Path $projectRoot 'STM32F405/motor.cpp'),
    (Join-Path $projectRoot 'STM32F405/RC.cpp'),
    (Join-Path $projectRoot 'STM32F405/Heat_limit.cpp'),
    (Join-Path $projectRoot 'STM32F405/board_comm_core.cpp'),
    $kinematicsSource,
    (Join-Path $PSScriptRoot 'chassis_control_test.cpp'),
    '-Wl,--gc-sections'
)
Build-And-Run 'chassis_control_test' $controlArguments

# Dual-board protocol and F405 receive state machine (no HAL/RTOS dependency).
Build-And-Run 'board_comm_test' @(
    '-std=c++11', '-pedantic', '-Wall', '-Wextra', '-Werror',
    (Join-Path $projectRoot 'STM32F405/board_comm_core.cpp'),
    (Join-Path $PSScriptRoot 'board_comm_test.cpp')
)

# Compile the actual CAN1 task in isolation with host transport/scheduler hooks.
$taskSource = Get-Content -LiteralPath (Join-Path $projectRoot 'STM32F405/taskslist.cpp') -Raw -Encoding UTF8
$heartbeatDefinition = [regex]::Match($taskSource,
    '(?ms)^namespace\s*\{\s*struct TASK_HEARTBEAT\b.*?^\}').Value
$taskFunction = [regex]::Match($taskSource,
    '(?ms)^void CanTransimtTask\(void\* pvParameters\)\s*\{.*?^\}').Value
$zeroDeclaration = 'constexpr bool zero_output_test = (BOARD_ZERO_OUTPUT_TEST != 0);'
if (!$heartbeatDefinition -or !$taskFunction -or !$taskFunction.Contains($zeroDeclaration)) {
    throw 'Cannot extract CAN1 task: update the test adapter for the current source layout.'
}
# Only the generated test copy allows selecting the otherwise disabled output branch.
$taskFunction = $taskFunction.Replace($zeroDeclaration,
    'const bool zero_output_test = test_zero_output;')
$generatedHeader = Join-Path $outputDirectory 'can1_transmit_task_under_test.h'
[System.IO.File]::WriteAllText($generatedHeader,
    $heartbeatDefinition + "`n" + $taskFunction + "`n",
    (New-Object System.Text.UTF8Encoding($false)))
$canTaskArguments = @(
    '-std=c++11', '-fpermissive', '-Wno-attributes', '-DSTM32F405xx', '-DARM_MATH_CM4'
) + @('-I' + $outputDirectory) + @($includeDirectories | ForEach-Object { '-I' + $_ }) + @(
    (Join-Path $PSScriptRoot 'can1_transmit_task_test.cpp')
)
Build-And-Run 'can1_transmit_task_test' $canTaskArguments
