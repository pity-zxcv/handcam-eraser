# Third-party software

| Component | Used by | License |
|---|---|---|
| OBS Studio / libobs headers (30.2.3) | `handcam-eraser.dll` | GPL-2.0-or-later |
| OpenCV 4.10 core, imgproc and imgcodecs, statically linked | `handcam-tracker.exe` | Apache-2.0 |
| zlib and libpng (bundled with OpenCV) | `handcam-tracker.exe` | zlib, libpng |
| ONNX Runtime 1.32.0 (`data/ml/onnxruntime.dll`, loaded only during setup) | `handcam-tracker.exe` | MIT |
| MobileSAM weights, converted to ONNX (`data/ml/enc.onnx`, `dec.onnx`) | setup | Apache-2.0 |

The license texts are in `licenses` and `data/ml` of the release zip.

This project is licensed under GPL-3.0-or-later, which is compatible with all of the above.
Source: https://github.com/obsproject/obs-studio, https://github.com/opencv/opencv, https://github.com/microsoft/onnxruntime, https://github.com/ChaoningZhang/MobileSAM
