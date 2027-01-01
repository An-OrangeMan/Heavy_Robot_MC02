param([string]$UV4='D:\Application\Keil V5\UV4\UV4.exe',[switch]$Rebuild,[switch]$WheelBench)
$ErrorActionPreference='Stop'
$dir=(Resolve-Path (Join-Path $PSScriptRoot '../MDK-ARM')).Path
$name='Heavy_Robot_MC02'
if($WheelBench){
    $name='Wheel_Bench'
    $xml=[IO.File]::ReadAllText((Join-Path $dir 'Heavy_Robot_MC02.uvprojx'))
    $xml=$xml.Replace('Heavy_Robot_MC02',$name).Replace('USE_HAL_DRIVER,STM32H723xx','USE_HAL_DRIVER,STM32H723xx,WHEEL_BENCH=1')
    if(!$xml.Contains('WHEEL_BENCH=1')){throw 'Missing wheel bench define'}
    [IO.File]::WriteAllText((Join-Path $dir "$name.uvprojx"),$xml)
}
$log="build-$([guid]::NewGuid().ToString('N')).log"
$action=if($Rebuild){'-r'}else{'-b'}
$p=Start-Process -FilePath $UV4 -WorkingDirectory $dir -ArgumentList @($action,"$name.uvprojx",'-j0','-o',$log) -PassThru -Wait -WindowStyle Hidden
$path=Join-Path $dir $log
Copy-Item -LiteralPath $path -Destination (Join-Path $dir "$name.build.log") -Force
Get-Content -LiteralPath $path | Select-String 'error|warning|Program Size|not created|Elapsed|Build Time'
if($p.ExitCode -eq 0){
    $memory=Join-Path $dir "$name/$name.map"
    if(!(Select-String -Path $memory -Pattern '^\s*rx\s+0x240[0-4][0-9a-fA-F]{4}\s+Data\s+64\s+robot_io' -Quiet)){throw 'Check UART5 DMA address in Keil map'}
    if(!(Select-String -Path $memory -Pattern '^\s*frame\s+0x240[0-4][0-9a-fA-F]{4}\s+Data\s+244\s+debug_uart' -Quiet)){throw 'Check USART1 DMA address in Keil map'}
}
if($p.ExitCode -ne 0){exit $p.ExitCode}
if(!(Select-String -Path $path -Pattern '0 Error\(s\)' -Quiet)){throw "Missing successful linker summary: $path"}
