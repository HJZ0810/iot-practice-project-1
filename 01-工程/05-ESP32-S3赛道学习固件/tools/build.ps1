param(
    [string]$IdfPath = $env:IDF_PATH,
    [string]$StagePath = (Join-Path $env:LOCALAPPDATA 'CodexIoT\trail-car-s3-gpio-test')
)

$ErrorActionPreference = 'Stop'
$project = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
$stage = [IO.Path]::GetFullPath($StagePath)
if ($stage -match '[^\x00-\x7F]' -or $stage -eq $project) {
    throw 'Choose a separate ASCII-only folder via -StagePath.'
}

if (-not (Get-Command idf.py -ErrorAction SilentlyContinue)) {
    if (-not $IdfPath) {
        $IdfPath = 'D:\Espressif\v6.1.1\esp-idf'
        if (-not $env:IDF_TOOLS_PATH -and (Test-Path -LiteralPath 'D:\Espressif\tools')) {
            $env:IDF_TOOLS_PATH = 'D:\Espressif\tools'
        }
    }
    $idfExport = Join-Path $IdfPath 'export.ps1'
    if (-not (Test-Path -LiteralPath $idfExport)) {
        throw 'Open the ESP-IDF PowerShell or provide -IdfPath.'
    }
    . $idfExport
}

$mainStage = Join-Path $stage 'main'
$build = Join-Path $stage 'build'
New-Item -ItemType Directory -Force -Path $mainStage | Out-Null
foreach ($projectFile in @('CMakeLists.txt', 'sdkconfig.defaults')) {
    Copy-Item -LiteralPath (Join-Path $project $projectFile) -Destination (Join-Path $stage $projectFile) -Force
}
Get-ChildItem -LiteralPath (Join-Path $project 'main') -File | ForEach-Object {
    Copy-Item -LiteralPath $_.FullName -Destination (Join-Path $mainStage $_.Name) -Force
}

$cloudPath = Join-Path $env:LOCALAPPDATA 'CodexIoT\trail-car-cloud.json'
$cloudHeader = Join-Path $mainStage 'trail_cloud_private.h'
if (Test-Path -LiteralPath $cloudPath) {
    $cloud = Get-Content -Raw -LiteralPath $cloudPath | ConvertFrom-Json
    if ($cloud.url -notmatch '^https://[a-zA-Z0-9.-]+/[a-zA-Z0-9/._-]+$' -or
        $cloud.device_token -notmatch '^[0-9a-f]{64}$') {
        throw 'Invalid trail-car cloud URL or device token.'
    }
    $private = @"
#pragma once
#define TRAIL_CLOUD_URL "$($cloud.url)"
#define TRAIL_CLOUD_TOKEN "$($cloud.device_token)"
"@
    if (-not (Test-Path -LiteralPath $cloudHeader) -or [IO.File]::ReadAllText($cloudHeader) -cne $private) {
        [IO.File]::WriteAllText($cloudHeader, $private)
    }
} elseif (Test-Path -LiteralPath $cloudHeader) {
    Remove-Item -LiteralPath $cloudHeader
}

$env:IDF_TARGET = 'esp32s3'
$configHash = (Get-FileHash -LiteralPath (Join-Path $stage 'sdkconfig.defaults')).Hash.Substring(0, 12)
$configPath = (Join-Path $stage "sdkconfig-$configHash").Replace('\', '/')
idf.py -C $stage -B $build "-DSDKCONFIG=$configPath" build
if ($LASTEXITCODE -ne 0) { throw "ESP-IDF build failed ($LASTEXITCODE)." }

$firmware = Join-Path $project 'firmware'
$relativeOutputs = @('trail_car.bin', 'bootloader\bootloader.bin', 'partition_table\partition-table.bin', 'flash_args')
foreach ($relative in $relativeOutputs) {
    $dest = Join-Path $firmware $relative
    New-Item -ItemType Directory -Path (Split-Path $dest) -Force | Out-Null
    Copy-Item -LiteralPath (Join-Path $build $relative) -Destination $dest -Force
}
Write-Host "Build: $build"
Write-Host "Flash files: $firmware"
Write-Host 'The build did not open a serial port or flash a device.'
