# Builds everything and makes dist\handcam-eraser-<version>-windows-x64.zip
# Needs: Visual Studio 2022 or newer with C++ and CMake, git, internet access on the first run.
param([string]$Work = "$PSScriptRoot\.build", [string]$OpenCV = "", [string]$Models = "", [int]$Jobs = 4)
$ErrorActionPreference = 'Stop'
[Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12; $ProgressPreference = 'SilentlyContinue'
function Fetch { param($url, $sha, $dir)  # downloads a zip, checks it and extracts it into $dir
  if (Test-Path "$dir\.ok") { return }
  $z = "$dir.zip"; Invoke-WebRequest $url -OutFile $z -UseBasicParsing
  if ((Get-FileHash $z -Algorithm SHA256).Hash -ne $sha) { Remove-Item $z; throw "$url does not have the expected SHA256" }
  if (Test-Path $dir) { Remove-Item $dir -Recurse -Force }
  Expand-Archive $z $dir; Remove-Item $z; New-Item -ItemType File "$dir\.ok" | Out-Null
}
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
    $off += 'IPP','ITT','OPENCL','DIRECTX','FFMPEG','MSMF','DSHOW','PROTOBUF','JPEG','TIFF','WEBP','OPENJPEG','JASPER','OPENEXR','ADE','LAPACK','EIGEN','WIN32UI','IMGCODEC_HDR','IMGCODEC_SUNRASTER','IMGCODEC_PXM','IMGCODEC_PFM' | ForEach-Object { "-DWITH_$_=OFF" }
    Run cmake -S "$Work\opencv-src" -B "$Work\opencv-build" -G Ninja -DCMAKE_BUILD_TYPE=Release '-DCMAKE_POLICY_VERSION_MINIMUM=3.5' '-DBUILD_LIST=core,imgproc,imgcodecs' -DBUILD_PNG=ON -DBUILD_ZLIB=ON -DBUILD_SHARED_LIBS=OFF -DBUILD_WITH_STATIC_CRT=ON -DCPU_DISPATCH=AVX2 @off "-DCMAKE_INSTALL_PREFIX=$OpenCV"
    Run cmake --build "$Work\opencv-build" --target install -j $Jobs
  }
}
# setup window: ONNX Runtime and the MobileSAM network (made by tools\export_mobilesam.py)
$ort = "$Work\onnxruntime"; Fetch 'https://github.com/microsoft/onnxruntime/releases/download/v1.32.0/onnxruntime-win-x64-1.32.0.zip' 'aaa1d04fcf86bd31e84b90bc0cbde80e632bd0720dcc5d8ba05c4fe45c09d127' $ort
$ort = "$ort\onnxruntime-win-x64-1.32.0"
if (-not $Models) { $Models = "$Work\models"; Fetch 'https://github.com/pity-zxcv/handcam-eraser/releases/download/models-1/handcam-models-1.zip' '37144320779bb092c4e29678419dfcef19586cbe8963627b2f3c04af0e716409' $Models }
$want = @{ 'enc.onnx' = 'd68b8edcaedf1334b3b44aa45fdfc539ff8720337a7333757db462b671a75506'; 'dec.onnx' = '9809911b56a830b74c131064e5e83cdcf20d17fb5ad58427e6215f3c5ad87d7b' }
foreach ($f in $want.Keys) { if ((Get-FileHash "$Models\$f" -Algorithm SHA256).Hash -ne $want[$f]) { throw "$f is not the expected file" } }
$ml = "$Work\ml"; if (Test-Path $ml) { Remove-Item $ml -Recurse -Force }; New-Item -ItemType Directory $ml | Out-Null
Copy-Item "$Models\enc.onnx", "$Models\dec.onnx", "$Models\LICENSE-MobileSAM.txt", "$ort\lib\onnxruntime.dll" $ml
Copy-Item "$ort\LICENSE" "$ml\LICENSE-onnxruntime.txt"; Copy-Item "$ort\ThirdPartyNotices.txt" "$ml\ThirdPartyNotices-onnxruntime.txt"
# the top-level OpenCVConfig.cmake does not know newer compilers; use the folder with the real targets
$cv = Split-Path (Get-ChildItem $OpenCV -Recurse -Filter OpenCVModules.cmake | Select-Object -First 1).FullName
if (Test-Path "$Work\plugin\CMakeCache.txt") { Remove-Item "$Work\plugin\CMakeCache.txt" }
Run cmake -S $PSScriptRoot -B "$Work\plugin" -G Ninja -DCMAKE_BUILD_TYPE=Release "-DOpenCV_DIR=$cv" -DOpenCV_STATIC=ON "-DOBS_HEADERS=$Work\obs-src\libobs" "-DORT_INCLUDE=$ort\include" "-DML_DIR=$ml"
Run cmake --build "$Work\plugin" -j $Jobs
Run ctest --test-dir "$Work\plugin" --output-on-failure
$ver = (Select-String -Path "$PSScriptRoot\CMakeLists.txt" -Pattern 'VERSION (\d+\.\d+\.\d+)').Matches[0].Groups[1].Value
$stage = "$Work\stage"; if (Test-Path $stage) { Remove-Item $stage -Recurse -Force }
Run cmake --install "$Work\plugin" --prefix $stage
New-Item -ItemType Directory "$stage\licenses" | Out-Null; Copy-Item "$OpenCV\LICENSE" "$stage\licenses\OpenCV-LICENSE.txt"; Copy-Item "$OpenCV\etc\licenses\*" "$stage\licenses"
$dist = "$Work\dist"; New-Item -ItemType Directory -Force $dist | Out-Null; $zip = "$dist\handcam-eraser-$ver-windows-x64.zip"
Compress-Archive -Path "$stage\*" -DestinationPath $zip -Force
"$((Get-FileHash $zip -Algorithm SHA256).Hash.ToLower())  $(Split-Path $zip -Leaf)" | Set-Content "$dist\SHA256SUMS.txt" -Encoding ascii
Write-Host "Done: $zip"
