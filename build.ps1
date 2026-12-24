# Builds everything and makes dist\handcam-eraser-<version>-windows-x64.zip
# Needs: Visual Studio 2022 or newer with C++ and CMake, git, internet access on the first run.
param([string]$Work = "$PSScriptRoot\.build", [string]$OpenCV = "", [int]$Jobs = 4)
$ErrorActionPreference = 'Stop'
function Run { param($exe) & $exe @args; if ($LASTEXITCODE) { throw "$exe failed ($LASTEXITCODE)" } }
$vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
$vs = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (-not $vs) { throw "Visual Studio with C++ tools was not found" }
cmd /c "`"$vs\VC\Auxiliary\Build\vcvars64.bat`" >nul 2>nul && set" | ForEach-Object { if ($_ -match '^([^=]+)=(.*)$') { Set-Item "env:$($matches[1])" $matches[2] } }
New-Item -ItemType Directory -Force $Work | Out-Null; $Work = (Resolve-Path $Work).Path
if (-not (Test-Path "$Work\obs-src\libobs\obs-module.h")) {
  Run git clone -q --depth 1 --branch 30.2.3 --filter=blob:none --sparse https://github.com/obsproject/obs-studio.git "$Work\obs-src"
  Run git -C "$Work\obs-src" sparse-checkout set libobs
}
if (-not $OpenCV) {
  $OpenCV = "$Work\opencv"
  if (-not (Test-Path "$OpenCV\OpenCVConfig.cmake")) {
    if (-not (Test-Path "$Work\opencv-src\CMakeLists.txt")) { Run git clone -q --depth 1 --branch 4.10.0 https://github.com/opencv/opencv.git "$Work\opencv-src" }
    $off = 'opencv_apps','TESTS','PERF_TESTS','JAVA','opencv_python3' | ForEach-Object { "-DBUILD_$_=OFF" }
    $off += 'IPP','ITT','OPENCL','DIRECTX','FFMPEG','MSMF','DSHOW','PROTOBUF','PNG','JPEG','TIFF','WEBP','OPENJPEG','JASPER','OPENEXR','ADE','LAPACK','EIGEN','WIN32UI' | ForEach-Object { "-DWITH_$_=OFF" }
    Run cmake -S "$Work\opencv-src" -B "$Work\opencv-build" -G Ninja -DCMAKE_BUILD_TYPE=Release '-DCMAKE_POLICY_VERSION_MINIMUM=3.5' '-DBUILD_LIST=core,imgproc' -DBUILD_SHARED_LIBS=OFF -DBUILD_WITH_STATIC_CRT=ON -DCPU_DISPATCH=AVX2 @off "-DCMAKE_INSTALL_PREFIX=$OpenCV"
    Run cmake --build "$Work\opencv-build" --target install -j $Jobs
  }
}
# the top-level OpenCVConfig.cmake does not know newer compilers; use the folder with the real targets
$cv = Split-Path (Get-ChildItem $OpenCV -Recurse -Filter OpenCVModules.cmake | Select-Object -First 1).FullName
if (Test-Path "$Work\plugin\CMakeCache.txt") { Remove-Item "$Work\plugin\CMakeCache.txt" }
Run cmake -S $PSScriptRoot -B "$Work\plugin" -G Ninja -DCMAKE_BUILD_TYPE=Release "-DOpenCV_DIR=$cv" -DOpenCV_STATIC=ON "-DOBS_HEADERS=$Work\obs-src\libobs"
Run cmake --build "$Work\plugin" -j $Jobs
Run ctest --test-dir "$Work\plugin" --output-on-failure
$ver = (Select-String -Path "$PSScriptRoot\CMakeLists.txt" -Pattern 'VERSION (\d+\.\d+\.\d+)').Matches[0].Groups[1].Value
$stage = "$Work\stage"; if (Test-Path $stage) { Remove-Item $stage -Recurse -Force }
Run cmake --install "$Work\plugin" --prefix $stage
$dist = "$Work\dist"; New-Item -ItemType Directory -Force $dist | Out-Null; $zip = "$dist\handcam-eraser-$ver-windows-x64.zip"
Compress-Archive -Path "$stage\*" -DestinationPath $zip -Force
"$((Get-FileHash $zip -Algorithm SHA256).Hash.ToLower())  $(Split-Path $zip -Leaf)" | Set-Content "$dist\SHA256SUMS.txt" -Encoding ascii
Write-Host "Done: $zip"
