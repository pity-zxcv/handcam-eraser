# Handcam Eraser

An OBS Studio filter that makes **your hand and arm see-through, or removes them,** in a mouse camera so viewers can see the mouse moving.

[日本語](README.ja.md)

![Camera, hand at 45 % and hand at 0 %, side by side](https://raw.githubusercontent.com/pity-zxcv/handcam-eraser/main/docs/demo.webp)

Real Valorant play. Left: the camera. Middle: hand and arm at 45 %. Right: 0 %. [Watch the 16 s video (60 fps, no sound)](https://github.com/pity-zxcv/handcam-eraser/releases/download/v3.1.0/handcam-eraser-demo.mp4)

- **Hand and arm opacity from 0 to 100 %**, set separately (0 % removes them)
- Optional arrow and trail that show the mouse motion, starting at the sensor. Sliders set where the sensor is
- One OBS filter. No Python and no AI model to install
- Nothing leaves your PC and nothing is recorded

## How it works

You first take pictures of the empty pad and of the mouse without your hand. While running, the filter finds the position and angle of the mouse from the pattern around the wheel, the colour and outline of the mouse, and Raw Input. **The live camera picture stays the base; only the hand and arm are blended towards a picture without a hand.** At 0 %, the mouse is drawn from the registered photos.

## Requirements

- Windows 10 / 11 x64 and a CPU with AVX2
- OBS Studio 30.2 or newer (tested on 30.2.3)
- A fixed camera looking down at the mouse, 60 fps recommended, **with the wheel area not covered by your hand**

## Install

1. Download the zip from [Releases](https://github.com/pity-zxcv/handcam-eraser/releases/latest). Extract the **whole** zip, close OBS and run `install.bat`.
2. In OBS, right-click the camera > Filters > "+" under Audio/Video Filters > "Hand Eraser (show only the mouse)".
3. If a monitor is in view, cover it with the pass-through area first.
4. Press "Start setup", **take the mouse and your hands out of view** and wait.
5. When the picture flashes green, put the mouse down the way you normally use it and let go. At each flash, move it to another place and angle (up to about 30 degrees either way). After 12 photos it finishes by itself (about 10 seconds of computing).
6. Use the mouse normally for a few seconds; camera delay and mouse sensitivity are calibrated automatically.

> The live picture, including your hand, is shown during setup. Do this **before** you start streaming.

Repeat the setup after changing the camera, pad, mouse, lighting or exposure. Fixed exposure, white balance and focus are recommended.

## Matching the game video

The picture is later than the game by the delay of your camera, often around 40 ms. The filter measures it and shows it in the status line.

**To line them up in recordings and streams**, add OBS's "Render Delay" filter to the game source and enter "camera delay + extra wait" (for example 43 + 33 = 76 ms). Only the recording or stream is delayed, not the game you play. Delay the audio by the same amount.

| Extra wait | Good for |
|---|---|
| 0 / 17 ms | As early as possible. The mouse under your hand trails behind while you carry it through the air |
| 33 ms (default) | Recommended |
| 66 ms | Most accurate, including lifts |

## Hand opacity

![The same moment with the camera, 45 % and 0 %](https://raw.githubusercontent.com/pity-zxcv/handcam-eraser/main/docs/comparison.png)

The white dot is the sensor, the arrow shows direction and speed, and the line is the path just travelled. Recorded with "arrow and trail" at 150 % length and 33 ms extra wait.

| Opacity | Look |
|---|---|
| **60-80 %** | Most natural, and your grip stays visible |
| 5-40 % | A faint hand; the mouse under it is filled in from photos |
| 0 % | No hand. The mouse is drawn from photos and keeps its shape in fast motion |

- **Above 0 %, your real hand and arm are visible on stream**
- **Even at 0 %, it cannot be guaranteed that your hand never shows.** While the position is lost, the filter keeps the mouse-coloured parts of the camera picture. A sleeve or glove of a similar colour, or part of a bright fingertip, can appear for a moment

## Accuracy

Measured on four recordings of real Valorant play (30 s each, white mouse, 60 fps, one setup) against a separate image recognition model that finds the front of the mouse. That reference is itself a few px off (the mouse is about 230 px wide).

| | 2.2.0 | 3.1.0 |
|---|---|---|
| Median difference | 7–11 px | 6–10 px |
| More than 60 px off | 21–29 % | 1–3 % |
| Position unknown | 1–15 % | 0–4 % |

This is the position measured in each camera frame. What is drawn can be further off in fast flicks and in the air (with 33 ms, more than 60 px off in about 16 % of fast-flick frames and 7 % of airborne frames).

## Sensor position and motion arrow

Moving the two sensor sliders shows a white dot on the picture for five seconds. Turn the mouse over, look where the sensor is, and match the dot.

You can show an arrow, an arrow with a trail, or only the dot. The arrow starts at the mouse sensor and points where the mouse is going. It gets longer with speed and changes from cyan through yellow to pink. It is computed from mouse input alone, so it disappears while the mouse is lifted.

- **Trail:** stays for 0.35, 1, 2 or 5 seconds. 5 seconds is handy for reviewing your own habits. It follows the mouse in the air too
- **Crosshair:** drawn at the sensor, straight with the picture or tilting with the mouse. Colour, opacity, horizontal and vertical length, thickness, gap, centre dot and outline can be set like a crosshair in a game

## Another picture instead of the mouse

Under "Show another picture instead of the mouse", choose a PNG with a transparent background and the front pointing up. It moves and turns like your mouse, for example a clean drawing of your mouse model or anything else. If hand and arm stay visible, they are laid over the picture (it can show through a little in the shade of the fingers). It looks best at 0 %. Pictures around 500 to 1000 px high work well.

## Cost

Measured on a Ryzen 9 9900X and Radeon RX 9070 XT. The effect on game frame rate has not been measured yet.

| | GPU per frame | CPU |
|---|---|---|
| Hand removed or see-through | about 0.14 ms (slow frames about 0.4 ms) | tracker: about 1 core |
| With arrow, 5 s trail and crosshair | about 0.16 ms | same + about 0.1 ms per frame |
| With another picture as well | about 0.20 ms | same |

## Limitations

- While you **carry the mouse through the air, and in the fastest flicks**, the mouse under your hand can be off
- While the mouse is hidden from the camera, for example behind a monitor, it is not shown
- Height and tilt while lifted and button presses are not reproduced
- The cable of a wired mouse disappears or looks wrong
- Grips that always cover the front of the mouse cannot be tracked accurately
- Combinations a photo cannot tell apart, such as a black mouse on a pure black pad, cannot be registered

## Troubleshooting

| Symptom | Try |
|---|---|
| "The picture keeps changing" during setup | Cover monitors with the pass-through area; check for flickering light |
| "Could not recognise the front" | More light, less glare, or choose the direction of the mouse manually |
| Black picture | The camera resolution differs from the registered one, or the profile is damaged. Check the status line and register again |
| The mouse often disappears | Faster shutter and more light; make sure the wheel area is visible |
| The motion drifts | Move the mouse around for a few seconds, especially after changing DPI |

The OBS log contains a line starting with `[handcam-eraser]` every minute.

## Privacy

- `handcam-tracker.exe` reads mouse movement only, never the keyboard, and has no network code
- Only the profile (pictures of pad and mouse) and calibration numbers are saved, in `%APPDATA%\obs-studio\plugin_config\handcam-eraser`
- **A profile (`.hcp`) contains pictures of your desk.** Do not attach it to public bug reports unless you are fine with that
- It does not touch games or send input. Compatibility with every anti-cheat has not been checked

## Build

Install Visual Studio 2022 or newer (C++ and CMake) and git, then run:

```powershell
./build.ps1
```

The zip appears in `.build\dist`. The first run builds OpenCV and takes several minutes.

## License

GPL-3.0-or-later. See [LICENSE](LICENSE) and [THIRD_PARTY.md](THIRD_PARTY.md). The mouse pad artwork visible in the demo pictures and video belongs to its artist and is not covered by this license.
