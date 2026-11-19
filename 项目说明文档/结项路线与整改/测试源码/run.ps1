param([Parameter(Mandatory=$true)][string]$ProjectRoot,
      [string]$Compiler='D:\mingw64\bin\gcc.exe',
      [string]$Output=(Join-Path $PSScriptRoot 'results'))
$ErrorActionPreference='Stop'
$src=Join-Path $ProjectRoot '从机\app'
New-Item -ItemType Directory -Path $Output -Force | Out-Null
& $Compiler -std=c99 -Wall -Wextra -I "$PSScriptRoot\stubs" -I "$src\mpu6050" "$PSScriptRoot\test_driver.c" "$src\mpu6050\mpu6050.c" -o "$Output\test_driver.exe"
if($LASTEXITCODE -ne 0){throw 'Driver test compilation failed'}
& "$Output\test_driver.exe" | Tee-Object -FilePath "$Output\driver-tests.txt"
if($LASTEXITCODE -ne 0){throw 'Driver tests failed'}
& $Compiler -std=c99 -Wall -Wextra -I "$PSScriptRoot\stubs" -I $src "$PSScriptRoot\test_analysis.c" "$src\dynamic.c" "$src\attitude.c" "$src\spectrum.c" "$src\telemetry.c" -lm -o "$Output\test_analysis.exe"
if($LASTEXITCODE -ne 0){throw 'Analysis test compilation failed'}
& "$Output\test_analysis.exe" | Tee-Object -FilePath "$Output\analysis-tests.txt"
if($LASTEXITCODE -ne 0){throw 'Analysis tests failed'}
& $Compiler -std=c99 -Wall -Wextra -I "$PSScriptRoot\stubs" -I $src "$PSScriptRoot\test_schedule.c" "$src\sensor_schedule.c" -o "$Output\test_schedule.exe"
if($LASTEXITCODE -ne 0){throw 'Sensor schedule test compilation failed'}
& "$Output\test_schedule.exe" | Tee-Object -FilePath "$Output\schedule-tests.txt"
if($LASTEXITCODE -ne 0){throw 'Sensor schedule tests failed'}
