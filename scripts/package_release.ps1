    param(
    [string]$MsysBin = "C:\msys64\ucrt64\bin",
    [switch]$KeepConsole,
    [switch]$BundleFolder,
    [switch]$ToDesktop
)

$ErrorActionPreference = "Stop"
$ProgressPreference = "SilentlyContinue"

$repoRoot = Split-Path -Parent $PSScriptRoot
Push-Location $repoRoot

try {
    $buildDir = Join-Path $repoRoot "build-release"
    $distRoot = Join-Path $repoRoot "dist"
    $singleExeMode = (-not $BundleFolder)
    $guiFlag = if ($KeepConsole) { "OFF" } else { "ON" }
    $singleFlag = if ($singleExeMode) { "ON" } else { "OFF" }

    Write-Host "[1/5] Configuring Release build (SingleExe=$singleFlag)..." -ForegroundColor Cyan
    cmake -S . -B $buildDir -G Ninja `
        -DCMAKE_BUILD_TYPE=Release `
        -DCUSTOM_PHYSICS_STATIC_RUNTIME=ON `
        -DCUSTOM_PHYSICS_SINGLE_EXE=$singleFlag `
        -DCUSTOM_PHYSICS_WIN32_GUI=$guiFlag
    if ($LASTEXITCODE -ne 0) { throw "CMake configure failed." }

    Write-Host "[2/5] Building Release binaries..." -ForegroundColor Cyan
    cmake --build $buildDir
    if ($LASTEXITCODE -ne 0) { throw "Release build failed." }

    Write-Host "[3/5] Running Release unit tests..." -ForegroundColor Cyan
    ctest --test-dir $buildDir --output-on-failure
    if ($LASTEXITCODE -ne 0) { throw "Release tests failed." }

    if (-not (Test-Path $distRoot)) {
        New-Item -ItemType Directory -Path $distRoot -Force | Out-Null
    }

    $exeSource = Join-Path $buildDir "CustomPhysicsEngine.exe"
    $stripTool = Join-Path $MsysBin "strip.exe"
    $objdump = Join-Path $MsysBin "objdump.exe"

    if ($singleExeMode) {
        Write-Host "[4/5] Producing single standalone CustomPhysicsStudio.exe..." -ForegroundColor Cyan
        $singleOut = Join-Path $distRoot "CustomPhysicsStudio.exe"
        Copy-Item $exeSource $singleOut -Force
        if (Test-Path $stripTool) {
            & $stripTool --strip-unneeded $singleOut
        }

        if ($ToDesktop) {
            $desktopDir = [Environment]::GetFolderPath("Desktop")
            $desktopExe = Join-Path $desktopDir "CustomPhysicsStudio.exe"
            Copy-Item $singleOut $desktopExe -Force
            Write-Host "  Copied standalone EXE to Desktop: $desktopExe" -ForegroundColor Green
        }

        Write-Host "[5/5] Verifying zero external MSYS2 DLL dependencies..." -ForegroundColor Cyan
        if (Test-Path $objdump) {
            $imports = & $objdump -p $singleOut | Select-String "DLL Name:\s*(.+)$"
            foreach ($match in $imports) {
                $dllName = $match.Matches[0].Groups[1].Value.Trim()
                if (Test-Path (Join-Path $MsysBin $dllName)) {
                    throw "Standalone EXE still depends on non-system DLL: $dllName"
                }
            }
        }

        $zipPath = Join-Path $distRoot "CustomPhysicsStudio-win64.zip"
        $stageDir = Join-Path $distRoot "_stage_zip"
        if (Test-Path $stageDir) { Remove-Item $stageDir -Recurse -Force }
        if (Test-Path $zipPath) { Remove-Item $zipPath -Force }
        New-Item -ItemType Directory -Path $stageDir -Force | Out-Null
        Copy-Item $singleOut (Join-Path $stageDir "CustomPhysicsStudio.exe") -Force

        Add-Type -AssemblyName System.IO.Compression.FileSystem
        [System.IO.Compression.ZipFile]::CreateFromDirectory(
            $stageDir,
            $zipPath,
            [System.IO.Compression.CompressionLevel]::Optimal,
            $false
        )
        Remove-Item $stageDir -Recurse -Force

        Write-Host ""
        Write-Host "Standalone single-file EXE ready:" -ForegroundColor Green
        Write-Host "  EXE : $singleOut"
        Write-Host "  ZIP : $zipPath"
    }
    else {
        Write-Host "[4/5] Assembling bundled distribution folder..." -ForegroundColor Cyan
        $distDir = Join-Path $distRoot "CustomPhysicsStudio"
        $zipPath = Join-Path $distRoot "CustomPhysicsStudio-win64.zip"
        if (Test-Path $distDir) { Remove-Item $distDir -Recurse -Force }
        if (Test-Path $zipPath) { Remove-Item $zipPath -Force }
        New-Item -ItemType Directory -Path $distDir -Force | Out-Null

        $exeDest = Join-Path $distDir "CustomPhysicsEngine.exe"
        Copy-Item $exeSource $exeDest -Force
        if (Test-Path $stripTool) {
            & $stripTool --strip-unneeded $exeDest
        }

        if (-not (Test-Path $objdump)) {
            throw "objdump.exe not found at $objdump"
        }

        $visited = @{}
        $queue = New-Object System.Collections.Generic.Queue[string]
        $queue.Enqueue($exeDest)
        while ($queue.Count -gt 0) {
            $binary = $queue.Dequeue()
            $imports = & $objdump -p $binary | Select-String "DLL Name:\s*(.+)$"
            foreach ($match in $imports) {
                $dllName = $match.Matches[0].Groups[1].Value.Trim()
                if ($visited.ContainsKey($dllName.ToLowerInvariant())) { continue }
                $visited[$dllName.ToLowerInvariant()] = $true
                $msysCandidate = Join-Path $MsysBin $dllName
                if (Test-Path $msysCandidate) {
                    $targetDll = Join-Path $distDir $dllName
                    Copy-Item $msysCandidate $targetDll -Force
                    $queue.Enqueue($targetDll)
                    Write-Host "  Bundled dependency: $dllName"
                }
            }
        }

        Write-Host "[5/5] Creating shareable ZIP archive..." -ForegroundColor Cyan
        Add-Type -AssemblyName System.IO.Compression.FileSystem
        [System.IO.Compression.ZipFile]::CreateFromDirectory(
            $distDir,
            $zipPath,
            [System.IO.Compression.CompressionLevel]::Optimal,
            $true
        )
        Write-Host ""
        Write-Host "Bundled distribution ready:" -ForegroundColor Green
        Write-Host "  Folder : $distDir"
        Write-Host "  Archive: $zipPath"
    }
}
finally {
    Pop-Location
}
