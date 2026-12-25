# Copies the plugin into the folder OBS Studio reads for every user, or removes it. Registered profiles are kept.
param([switch]$Remove, [string]$Target = "$env:ProgramData\obs-studio\plugins\handcam-eraser")
$ja = (Get-Culture).TwoLetterISOLanguageName -eq 'ja'
function Say($j, $e, $c = 'White') { Write-Host $(if ($ja) { $j } else { $e }) -ForegroundColor $c }
$src = "$PSScriptRoot\handcam-eraser"
if (Get-Process obs64 -ErrorAction SilentlyContinue) { Say 'OBS が起動中です。OBS を閉じてから、もう一度実行してください。' 'OBS Studio is running. Close it and run this again.' Yellow; exit 1 }
try {
  if ($Remove) {
    if (Test-Path $Target) { Remove-Item $Target -Recurse -Force -ErrorAction Stop }
    Say '取り外しました。登録データは %APPDATA%\obs-studio\plugin_config\handcam-eraser に残っています (不要なら削除してください)。' 'Removed. Your profiles remain in %APPDATA%\obs-studio\plugin_config\handcam-eraser; delete them if you do not need them.' Green; exit 0
  }
  if (-not (Test-Path "$src\bin\64bit\handcam-eraser.dll")) { Say 'zip を全部展開してから実行してください。' 'Extract the whole zip first, then run this.' Red; exit 1 }
  Get-ChildItem $src -Recurse -File | Unblock-File
  New-Item -ItemType Directory -Force $Target -ErrorAction Stop | Out-Null
  Copy-Item "$src\*" $Target -Recurse -Force -ErrorAction Stop
  foreach ($f in 'bin\64bit\handcam-eraser.dll', 'bin\64bit\handcam-tracker.exe', 'data\ml\onnxruntime.dll', 'data\ml\enc.onnx', 'data\ml\dec.onnx') { if ((Get-FileHash "$src\$f").Hash -ne (Get-FileHash "$Target\$f").Hash) { throw "$f was not copied correctly" } }
  Say '入りました。OBS を起動し、カメラを右クリック →「フィルタ」→ 効果フィルタではなく「音声/映像フィルタ」の「+」→「手消し」を追加してください。' 'Installed. Start OBS, right-click your camera > Filters > "+" under Audio/Video Filters > "Hand Eraser".' Green
} catch { Say "失敗しました: $_" "Failed: $_" Red; exit 1 }
