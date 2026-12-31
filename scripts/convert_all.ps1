$srcRoot = "D:\solarrobot_twin_project\datasets\raw"
$dstRoot = "D:\solarrobot_twin_project\datasets\raw_converted"
$logFile = "D:\solarrobot_twin_project\conversion_log.txt"

$rellisExcludes = @(
    "--exclude-topic", "/mcu/status",
    "--exclude-topic", "/os1_node/imu_packets",
    "--exclude-topic", "/os1_node/lidar_packets",
    "--exclude-topic", "/imu/data_raw",
    "--exclude-topic", "/imu/mag"
)

$bags = Get-ChildItem -Path $srcRoot -Filter "*.bag" -Recurse | Sort-Object FullName
$total = $bags.Count
$i = 0

"=== Start prevodu: $(Get-Date) (celkem $total bagu) ===" | Out-File -FilePath $logFile -Append -Encoding UTF8

foreach ($bag in $bags) {
    $i++
    $relDir = $bag.DirectoryName.Substring($srcRoot.Length).TrimStart("\")
    $outParent = Join-Path $dstRoot $relDir
    $outDir = Join-Path $outParent $bag.BaseName

    if (Test-Path (Join-Path $outDir "metadata.yaml")) {
        Write-Host "[$i/$total] PRESKAKUJI (uz hotovo): $relDir\$($bag.Name)" -ForegroundColor Yellow
        continue
    }

    if (Test-Path $outDir) {
        Remove-Item -Recurse -Force $outDir
    }
    New-Item -ItemType Directory -Force -Path $outParent | Out-Null

    Write-Host "[$i/$total] PREVADIM: $relDir\$($bag.Name) ..." -ForegroundColor Cyan

    $argsList = @("-m", "rosbags.convert", "--src", $bag.FullName, "--dst", $outDir, "--dst-storage", "mcap")
    if ($relDir -like "RELLIS_3D*") {
        $argsList += $rellisExcludes
    }

    & py @argsList
    if ($LASTEXITCODE -eq 0 -and (Test-Path (Join-Path $outDir "metadata.yaml"))) {
        $msg = "[OK]    $relDir\$($bag.Name)"
        Write-Host $msg -ForegroundColor Green
        $msg | Out-File -FilePath $logFile -Append -Encoding UTF8
    } else {
        $msg = "[CHYBA] $relDir\$($bag.Name) (exit code: $LASTEXITCODE)"
        Write-Host $msg -ForegroundColor Red
        $msg | Out-File -FilePath $logFile -Append -Encoding UTF8
        if (Test-Path $outDir) { Remove-Item -Recurse -Force $outDir }
    }
}

"=== Konec prevodu: $(Get-Date) ===" | Out-File -FilePath $logFile -Append -Encoding UTF8
Write-Host "`nHotovo. Vysledky jsou v $logFile" -ForegroundColor Green
