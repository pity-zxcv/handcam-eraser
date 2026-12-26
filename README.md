# Handcam Eraser

An OBS Studio filter that makes **your hand and arm see-through, or removes them,** in a mouse camera so viewers can see the mouse moving. It can also put **the right hand and arm of a VRM avatar** on the mouse instead.

[日本語](README.ja.md)

![Camera, hand at 45 % and hand at 0 %, side by side](https://raw.githubusercontent.com/pity-zxcv/handcam-eraser/main/docs/demo.webp)

Real Valorant play. Left: the camera. Middle: hand and arm at 45 %. Right: 0 %. [Watch the 16 s video (60 fps, no sound)](https://github.com/pity-zxcv/handcam-eraser/releases/download/v3.1.0/handcam-eraser-demo.mp4)

- **Hand and arm opacity from 0 to 100 %**, set separately (0 % removes them)
- Optional arrow and trail that show the mouse motion, starting at the sensor. Sliders set where the sensor is
- **VRM 0.x / 1.0:** hides your real hand and arm and puts the hand of your avatar on the mouse (no model is included)
- One OBS filter. No Python and nothing else to install. The AI used for setup is included and runs on your PC, only during setup
- English or Japanese, chosen near the top of the filter settings ("Language / 言語")
- Nothing leaves your PC and nothing is recorded

## How it works

You first take pictures of the empty pad and of the mouse without your hand. A small segmentation network (MobileSAM, included) finds the outline of the mouse in each photo. From all photos together, a simple solid model of the mouse and the angle of the camera are worked out.

While running, the filter finds the position and angle of the mouse from the pattern around the wheel, the colour and outline of the mouse, the lines of the solid model (such as the gap between the buttons) and Raw Input. **The live camera picture stays the base; only the hand and arm are blended towards a picture without a hand.** At 0 %, the mouse is drawn from the registered photos, shaped by the solid model.

## Requirements

- Windows 10 / 11 x64 and a CPU with AVX2
- OBS Studio 30.2 or newer (tested on 30.2.3)
- A fixed camera looking down at the mouse, 60 fps recommended, **with the wheel area not covered by your hand**

## Install and update

1. Download the zip (about 30 MB) from [Releases](https://github.com/pity-zxcv/handcam-eraser/releases/latest) and extract the **whole** zip.
2. Close OBS and run `install.bat`.
3. In OBS, right-click the camera > Filters > "+" under Audio/Video Filters > "Hand Eraser (show only the mouse)".

To update, do steps 1 and 2. Your filter and your previous registration keep working, but registering again is recommended because 3.4.0 finds more accurate outlines.

## Register your mouse

> The live picture, including your hand, is shown during setup. Do this **before** you start streaming.

1. Press "Open the setup window" in the filter. It has three steps: bare pad, photos, check.
2. If a monitor or anything else that moves is in view, press "Leave out areas" first and mark it (see below).
3. Take the mouse and your hands out of view and press "Shoot". The bare pad is photographed.
4. Put the mouse roughly where the dotted shape is. Its place and angle (straight, about 20 and 40 degrees to either side) change every time. If you cannot put it there, press "Another place".
5. Press "Shoot" or Space and **take your hand out of view within 2 seconds**. Nothing is photographed unless you press it.
6. The outline that was found is drawn on each photo at once. Click a photo to enlarge it. If the line is off, correct it by hand (see below) or delete the photo with the x. Green is OK, yellow is used but should be checked, red is not used. The number of photos starts at 16 and can be set from 5 to 24 with "-" and "+".
7. Press "Build", check the result and press "Use this". The previous registration is kept until then. The first time a new registration is used, building the solid model takes 5 to 10 seconds.
8. Use the mouse normally for a few seconds; camera delay and mouse sensitivity are calibrated automatically.

Repeat the setup after changing the camera, pad, mouse, lighting or exposure. Fixed exposure, white balance and focus are recommended.

### Correct an outline by hand

Use this when the line on a photo does not fit the mouse, while taking photos or in the last step.

1. Click the photo and press "Correct outline".
2. Drag the line onto the edge of the mouse. Nearby parts of the line move with it; scroll to change how much. Keep shadows and artwork outside.
3. "Brighten" helps with dark pictures. "Undo" and "Original line" take changes back.
4. Press "Done". This photo uses your line exactly as you draw it.

### Areas to leave out

Drag over monitors, cloths, spare mice and so on; you can mark several. The camera picture stays as it is there and the mouse is never looked for. Drag a corner dot to reshape, the inside to move, and press the x to delete.

- **Always mark a monitor that shows moving pictures.** Everything you do not mark becomes a still picture
- **Do not mark places your hand passes.** Your hand would be visible there
- To change only the areas of an existing registration, mark them and press "Apply to the present registration"

## Hand of a 3D model (VRM)

![Left: the camera. Right: the hand of a VRM model](https://raw.githubusercontent.com/pity-zxcv/handcam-eraser/main/docs/vrm.webp)

Left: the camera. Right: the filter with a VRM model. [Watch the 16 s video (60 fps, no sound)](https://github.com/pity-zxcv/handcam-eraser/releases/download/v3.3.0/handcam-eraser-vrm-demo.mp4)

1. Register your mouse first.
2. In the group "Hand of a 3D model (VRM)", tick "Enable" and choose the file under "Model (.vrm)".
3. Choose the grip: palm, claw or fingertip.
4. If the hand is off, adjust size, position, height, direction and wrist angle. "Elbow position: right" changes the direction of the arm.
5. Tick "Move the fingers on clicks" if you like.

- The hand follows the position and angle of the mouse. **Your real finger movements are not read from the camera**; the fingers keep the chosen grip
- Right hand only. No VRM file is included; check the terms of the model you use
- While it is on, the extra wait is at least 0.1 s so that fast motion is matched correctly. Only this picture is delayed, not your game
- Your real hand and arm are hidden whatever the opacity settings are. As with 0 %, a fingertip or sleeve can appear for a moment while the position is lost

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

Position, measured with 3.1.0 on four recordings of real Valorant play (30 s each, white mouse, 60 fps, one setup) against a separate image recognition model that finds the front of the mouse. That reference is itself a few px off (the mouse is about 230 px wide).

| | 2.2.0 | 3.1.0 |
|---|---|---|
| Median difference | 7–11 px | 6–10 px |
| More than 60 px off | 21–29 % | 1–3 % |
| Position unknown | 1–15 % | 0–4 % |

This is the position measured in each camera frame. What is drawn can be further off in fast flicks and in the air (with 33 ms, more than 60 px off in about 16 % of fast-flick frames and 7 % of airborne frames).

Angle, 3.3.0: in quick turns, 90 % of the frames were within about 0.6 degrees, compared with about 10 degrees in the development build before the solid model (45 s of real play, one setup). The reference is the tracker's own measurement of the lines on the mouse, so take it as a rough guide.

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
| Hand of a 3D model (about 260,000 triangles) | about 0.5 ms | (only GPU measured) |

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
| "A part needed for setup could not be loaded" | Extract the whole zip and install again. If that does not help, update the Microsoft Visual C++ Redistributable (x64) |
| "No mouse found" | Check that the mouse is on the pad and not inside an area left out; adjust the light |
| The outline does not fit the mouse | Click the photo, press "Correct outline" and drag the line |
| "A hand is in the photo" without a hand | Click the photo and press "There is no hand: use this photo" |
| Your hand stays visible in one place | Check whether that place is inside an area left out |
| "Cannot be used" next to the VRM model | Check that the file is a VRM model |
| "Could not recognise the front" | More light, less glare, or choose the direction of the mouse manually |
| Black picture | The camera resolution differs from the registered one, or the profile is damaged. Check the status line and register again |
| The mouse often disappears | Faster shutter and more light; make sure the wheel area is visible |
| The motion drifts | Move the mouse around for a few seconds, especially after changing DPI |
| Fast motion is blurred and off | Fix the exposure at about 1/250 s and add light |

The OBS log contains a line starting with `[handcam-eraser]` every minute.

## Privacy

- `handcam-tracker.exe` reads mouse movement only. While "Move the fingers on clicks" is on, it also reads when the left and right buttons are pressed, without storing it. It never reads the keyboard and has no network code
- Only the profile (pictures of pad and mouse) and calibration numbers are saved, in `%APPDATA%\obs-studio\plugin_config\handcam-eraser`
- **A profile (`.hcp`) contains pictures of your desk.** Do not attach it to public bug reports unless you are fine with that
- It does not touch games or send input. Compatibility with every anti-cheat has not been checked

## Build

Install Visual Studio 2022 or newer (C++ and CMake) and git, then run:

```powershell
./build.ps1
```

The zip appears in `.build\dist`. The first run builds OpenCV, downloads ONNX Runtime and the setup network, and takes several minutes.

## License

GPL-3.0-or-later. See [LICENSE](LICENSE) and [THIRD_PARTY.md](THIRD_PARTY.md). The mouse pad artwork visible in the demo pictures and video belongs to its artist and is not covered by this license.
