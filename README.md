<h1 align="center">Michael’s Engineering Portfolio</h1>

<p align="center"><b>Assistive devices for walking, built and tested from sensor to software</b></p>

<p align="center">
  <a href="#ai-assist-cane">AI Assist Cane</a> ·
  <a href="#smart-sock">Smart Sock</a> ·
  <a href="#skills-and-where-to-see-them">Skills</a>
</p>

I am currently a high schooler at St. Andrew’s School (DE), and I have a passion for building assistive technologies. This portfolio presents two of my projects: a white cane that detects tactile paving for visually impaired pedestrians and a pair of socks designed to give vibration cues to people who deal with freezing of gait. Each page explains what the device does, how I built it, and what I have measured.

I led the design, development, and testing of both projects in the lab. I worked with a different mentor on each project.

## AI Assist Cane

<table>
  <tr>
    <td width="34%" align="center">
      <a href="ai-smart-cane/README.md"><img src="ai-smart-cane/media/assembled-cane.jpg" alt="Assembled AI Assist Cane with a yellow camera mount halfway up the shaft, a white Raspberry Pi housing below it, and a round sensor at the tip" width="220"></a>
    </td>
    <td>
      <b>Supervised lab project · computer vision, sensor design, 3D printing</b>
      <br><br>
      I started this project after seeing bicycles blocking tactile paving in Shanghai. To that end, I developed a cane that uses a camera to follow tactile paths and detect obstacles, with a contact sensor to recognize raised dots that mark decision-point locations along the route.
      <br><br>
      In this project, I built and tested ten different versions of the cane’s optical sensor, which is mounted at the tip of the cane. In the same dot-tile test, the detection accuracy greatly improved from <b>8 of 20</b> on the first design to <b>19 of 20</b> on the last. I also outlined tactile paving by hand in about <b>1,400 images</b> and used those outlines to train a segmentation model with the open-source YOLOv8 software.
      <br><br>
      <a href="ai-smart-cane/README.md"><b>Read the AI Assist Cane project →</b></a>
    </td>
  </tr>
</table>

### Ten sensor prototypes, one measured improvement

I tested each sensor with 20 presses on a tactile surface and 20 on a flat surface.

| Early sensor (P1) | Selected sensor (P10) |
| :---: | :---: |
| <img src="ai-smart-cane/media/tactile-response-p1.jpg" alt="P1 sensor camera view with a faint contact pattern against a blue background" width="320"> | <img src="ai-smart-cane/media/tactile-response-p10.jpg" alt="P10 sensor camera view with a distinct dark circular contact pattern" width="320"> |
| **8 of 20** dot presses detected | **19 of 20** dot presses detected |
| 3 false alerts in 20 flat presses | 1 false alert in 20 flat presses |

[See all ten prototypes and their results](ai-smart-cane/README.md#optical-tip-sensor)

## Smart Sock

<table>
  <tr>
    <td width="34%" align="center">
      <a href="smart-sock/README.md"><img src="smart-sock/media/dual-sock-prototype.jpg" alt="Pair of black prototype socks with controller boxes at the top, laid beside two flexible pressure-sensing insoles" width="260"></a>
    </td>
    <td>
      <b>Supervised lab project · wearable hardware, embedded programming, wireless sensing</b>
      <br><br>
      Each sock is equipped with an 18-point pressure insole that streams readings via Bluetooth, along with a motion sensor, eight vibration motors, and an ESP32 controller.
      <br><br>
      I led the technical work on this project under my mentor’s supervision. I wrote the firmware for both ESP32 controllers, programmed the wireless exchange and motor patterns, built the web dashboard, designed the 3D enclosures, and sewed the motors inside the socks.
      <br><br>
      <a href="smart-sock/README.md"><b>Read the Smart Sock project →</b></a> · <a href="smart-sock/data/README.md">See the walking trial log</a>
    </td>
  </tr>
</table>

## Skills and where to see them

Each skill below links to the work that demonstrates it.

| Skill | Evidence |
| --- | --- |
| Machine learning and computer vision | Labeled about 1,400 images and trained a YOLOv8 segmentation model to find tactile paving; used OpenCV contrast enhancement and circle detection to read the tip sensor. [Cane](ai-smart-cane/README.md#how-it-works) |
| Prototyping and experimental testing | Built ten tip-sensor prototypes, measured each with the same 40 presses, and raised detection from 8 of 20 to 19 of 20. [Cane](ai-smart-cane/README.md#optical-tip-sensor) |
| Mechanical design and 3D printing | Designed and printed the cane’s adjustable camera mount and electronics clamp. [Cane](ai-smart-cane/README.md#hardware-and-integration) |
| Embedded programming | Wrote ESP32 firmware for Bluetooth sensing, board-to-board messaging, and non-blocking motor control in C++; drove a speech module over I2C and an LED ring over SPI from a Raspberry Pi in Python. [Smart Sock](smart-sock/README.md#how-it-works) · [Cane code](ai-smart-cane/code/README.md) |
| Systems integration | Split the cane’s work between a Raspberry Pi and a host computer that exchange video and commands over the network; kept two wearable controllers exchanging gait timing every 50 ms. [Cane](ai-smart-cane/README.md#hardware-and-integration) · [Smart Sock](smart-sock/README.md#how-it-works) |

**Tools:** Python, C++, OpenCV, Ultralytics YOLOv8, Raspberry Pi, ESP32 (Arduino), 3D printing
