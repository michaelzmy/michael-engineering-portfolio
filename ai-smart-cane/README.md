[All projects](../README.md) · **AI Assist Cane** · [Smart Sock](../smart-sock/README.md)

# AI Assist Cane

I started this project after seeing bicycles blocking tactile paving in Shanghai. To that end, I developed a cane that uses a camera to follow tactile paths and detect obstacles, with a contact sensor to recognize raised dots that mark decision-point locations along the route.

I first met my mentor online after I reached out to share my idea for the AI Cane. He gave me occasional guidance as I explored machine learning for the cane’s vision system and shared a research paper on optical tactile sensing. That paper was where it started: could a sensor feel the raised dots on tactile paving as a foot does? I led the development in the lab. I labeled about 1,400 training images by hand, trained the YOLOv8 model, worked through ten sensor designs by trial and error, programmed the Raspberry Pi and the N150 computer, and tested the system outside.

<img src="media/outdoor-cane-test.jpg" alt="AI Assist Cane prototype lying on a strip of tactile paving, connected by cable to a laptop during an outdoor test" width="620">

*An outdoor test on tactile paving. A cable connects the cane to the laptop used during the test.*

<img src="media/path-deviation.jpg" alt="Software view showing the paving outline and center measurement with a corrected left-turn label" width="620">

*The green outline marks the detected tactile paving. I corrected the left-turn label in this screenshot to match the measured deviation.*

[Open the full research poster](media/research-poster.png) for the cane assembly, sensor designs, and experiment tables.

## How it works

### Vision and guidance

For the vision system, I annotated about 1,400 images by hand through segmentation and used them to train a YOLOv8 model. I compared the positions of the detected paving with the center of the image to generate left and right steering cues for the user.

The system also checks where detected obstacles overlap the path and gives obstacle warnings priority over steering prompts.

<img src="media/hand-drawn-paving-masks.jpg" alt="Two of my hand-labeled paving images, with outlines around separated sections of paving and around a bend beside a manhole" width="760">

*Above are two images I’ve labeled by hand. One of them shows tactile paving that stops and resumes across a gap. The other shows tactile paving that bends beside a manhole. As shown, the mask covers the overall shape of the pavements so the centroid steering would be able to use it to calculate the midpoint.*

### Optical tip sensor

For the contact sensor, I used translucent and semi-translucent silicone layers with different levels of hardness and used a vacuum to remove excess bubbles that could obscure the camera view. When the sensor was pressed against a raised dot, a small camera captured how the silicone deformed. In total, I experimented with and compared ten sensor designs and used OpenCV’s Hough Circle Transform to detect the circular contact pattern.

I used the [9DTact](https://linchangyi1.github.io/9DTact/) design paper written by Changyi Lin and colleagues as a starting point for my project. My sensor was built with three different layers: the clear layer lets light go through, the semi-transparent layer spreads the LED light, and the light-blocking layer keeps outside light from obscuring the contact pattern.

<img src="media/exploded-tactile-sensor.jpg" alt="Exploded view of the optical contact sensor showing the mounting bracket, camera, cylindrical housing, LED light strip, and transparent, semi-transparent, and light-blocking layers" width="680">

*Exploded view of my cane-tip sensor. The LED strip provides controlled lighting so the camera can see the contact pattern in the layered sensor.*

In my first prototype of the sensor, pressing it against a dot produced a faint circular pattern, which was hard for the camera to run algorithms over. Adding an LED light strip and adjusting the silicone recipe allowed the pattern to be clearly shown. Across the ten designs, the detection improved from 8 out of 20 raised dot presses to 19 out of 20.

This experience let me realize a different approach that I should take when troubleshooting. Instead of solely focusing on software issues, I now look at what the camera actually sees and whether a change in lighting, material, or geometry could make the feature easier for the software to detect.

I tested each sensor with 20 presses on a tactile surface and 20 on a flat surface. The first sensor prototype successfully detected 8 out of 20 raised dots, and the final prototype detected 19 out of 20 and produced one false alert.

| Early sensor (P1) | Selected sensor (P10) |
| :---: | :---: |
| ![P1 sensor camera view with a faint contact pattern against a blue background](media/tactile-response-p1.jpg) | ![P10 sensor camera view with a distinct dark circular contact pattern](media/tactile-response-p10.jpg) |
| **8 of 20** dot-tile presses detected | **19 of 20** dot-tile presses detected |
| 3 false alerts in 20 flat-surface presses | 1 false alert in 20 flat-surface presses |

Between sensor prototypes P9 and P10, I decided to keep the embedded lighting and changed the middle layer from 3 mm of pink silicone to 1.5 mm of semi-transparent silicone. In testing to figure out which worked out better, the dot detections went from **18 of 20 to 19 of 20**, and false alerts on the flat surface fell from **two to one**.

<details>
<summary>View photos and results for all 10 tested sensor prototypes</summary>

The photos show each sensor’s camera view while pressed. Each count is out of 20 presses. The overall scores are from the [research poster](media/research-poster.png).

| Prototype | Pressed sensor view | Dots detected | False alerts on flat | Score |
| --- | :---: | ---: | ---: | ---: |
| P1 | <img src="media/tactile-response-p1.jpg" alt="P1 pressed sensor view showing a faint pattern against a blue background" width="150"> | 8 of 20 | 3 of 20 | 3 |
| P2 | <img src="media/tactile-response-p2.jpg" alt="P2 pressed sensor view showing a soft dark center" width="150"> | 9 of 20 | 3 of 20 | 4 |
| P3 | <img src="media/tactile-response-p3.jpg" alt="P3 pressed sensor view showing speckled reflections around the contact pattern" width="150"> | 14 of 20 | 4 of 20 | 5 |
| P4 | <img src="media/tactile-response-p4.jpg" alt="P4 pressed sensor view showing a dark center and pale halo" width="150"> | 12 of 20 | 8 of 20 | 5 |
| P5 | <img src="media/tactile-response-p5.jpg" alt="P5 pressed sensor view showing a muted dark center against pink" width="150"> | 15 of 20 | 2 of 20 | 6 |
| P6 | <img src="media/tactile-response-p6.jpg" alt="P6 pressed sensor view showing a dark blue-green circle" width="150"> | 17 of 20 | 3 of 20 | 7 |
| P7 | <img src="media/tactile-response-p7.jpg" alt="P7 pressed sensor view showing a blue-green circle near the lower center" width="150"> | 17 of 20 | 3 of 20 | 7 |
| P8 | <img src="media/tactile-response-p8.jpg" alt="P8 pressed sensor view showing a soft dark center and visible outer rim" width="150"> | 18 of 20 | 4 of 20 | 8 |
| P9 | <img src="media/tactile-response-p9.jpg" alt="P9 pressed sensor view showing a rounded dark center and pale halo" width="150"> | 18 of 20 | 2 of 20 | 9 |
| **P10** | <img src="media/tactile-response-p10.jpg" alt="P10 pressed sensor view showing a distinct dark circular contact pattern" width="150"> | **19 of 20** | **1 of 20** | **10** |

</details>

### Hardware and integration

I designed and 3D printed an adjustable camera mount and a clamp that secures the electronics to the cane. A Raspberry Pi on the cane runs local contact sensing and controls speech and LED feedback. It streams ground-facing video to an Intel N150 computer, which runs the heavier vision models and sends back steering and hazard commands.

### Detection methods

| Task | How it works |
| --- | --- |
| Find tactile paving | A YOLOv8 model trained on my annotations produces a paving mask. |
| Estimate path deviation | I take a thin horizontal slice of the mask, keep its largest contour, and use image moments to find its center. I compare that center with the middle of the image to estimate lateral deviation. |
| Classify obstacles | A separate YOLOv8n detector finds common objects such as people and bicycles. I test object boxes for overlap with an expanded paving mask for caution and with the original mask for blockage. |
| Detect raised dots | The contact camera image is converted to grayscale, enhanced with CLAHE, and smoothed with a Gaussian blur. The Hough Circle Transform finds circular contact patterns, and the Pi triggers a spoken cue and an LED signal. |

## Project code

- [Host client](code/pc_client_main.py) receives the camera stream, runs the paving and obstacle models, and sends guidance commands.
- [Raspberry Pi program](code/raspi_client_main.py) streams the ground camera, runs the contact sensor locally, and controls speech and LEDs.
- [Circle detection demo](code/script2.py) displays a detected circle, its center, and its radius using a single camera.

[Setup and prototype notes](code/README.md)

## What I tested

By the end of this project, I had tested the integrated system that provided directional cues, obstacle warnings, and raised-dot detection indoors and outdoors.

In a separate vision test at a confidence threshold of 0.7, the model detected paving in 95 of the 99 observations where it was present and gave one false alert. During the integrated tests, worn paving and paving that was mostly blocked were harder for the camera to recognize.

The [host script](code/pc_client_main.py) defaults to **0.5**.

The prototype also depends on a separate host computer, which limits portability. The walking tests evaluated device behavior and were outside a formal user study.

## Credits

- The tip sensor’s optical design comes from [9DTact](https://linchangyi1.github.io/9DTact/) by Changyi Lin and colleagues.
- Poster figure 1, car blocking tactile paving: Colin Rowan, [“Blind Lanes” in China](https://psuchina.wordpress.com/2012/07/27/blind-lanes-in-china/), Transplanet (2012).
- Poster figure 2, bicycle blocking tactile paving: ifanr (爱范儿), [article published by Huxiu](https://www.huxiu.com/article/209849.html) (2017).

[All projects](../README.md) · [Smart Sock](../smart-sock/README.md)
