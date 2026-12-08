# Smart Sock

People with Parkinson's disease often experience freezing of gait. This can cause them to stop mid-stride, as if their feet were glued to the floor, without warning.

My project explores how pressure and motion data together could detect patterns when walking breaks down and, using that information, trigger a vibration cue on the leg at the right moment.

I found my mentor, Jing Shi, a science mentor at the Qisi Laboratory, by emailing the lab to ask whether I could work on an assistive-technology project over the summer. I worked at the lab in person for two weeks over the summer, six hours a day. Over those two weeks, I was really appreciative of the guidance I received, and I launched the project. I was then able to apply that knowledge and complete the project on my own over the course of several months.

The technical work was mine: the firmware for both ESP32 controllers, the wireless exchange between socks, motor patterns, the web dashboard, the 3D enclosures, and sewing the motors inside the socks.

The pressure insoles are commercial Bluetooth modules from Guantuo Electronics.

<img src="media/dual-sock-prototype.jpg" alt="Pair of black prototype socks with controller boxes at the top, laid beside two flexible pressure-sensing insoles" width="560">

*The second prototype: two socks, each with its controller at the top, and the two 18-point pressure insoles.*

## Two prototypes

At the beginning, I focused solely on measuring the pressure and timing of one foot. However, I quickly gathered that freezing often shows up as a loss of coordination between the two feet. Focusing on one single foot fails to track when steps fall out of rhythm and weight stops shifting from side to side. To explore whether I could measure that loss of coordination, I built a pair of socks that communicated with each other.

My first prototype waited for a period of little leg movement before giving a cue. That meant standing still on purpose could also trigger the rule. In the second version, I compared where each foot was in its stride so I could explore giving a cue when the steps fell out of rhythm.

<img src="media/first-prototype-wiring.jpg" alt="Grey prototype sock on a wearer’s leg with red and black motor wires running down the shin and around the foot" width="360">

*The first prototype, with motor leads routed down the leg during assembly.*

## How it works

Each sock has its own ESP32. An 18-point pressure insole sends readings to it over Bluetooth Low Energy, and an MPU-6050 motion sensor on the sock tracks leg orientation. The two controllers exchange gait summaries over ESP-NOW, and each sock carries eight vibration motors.

Programmed in C++, each ESP32 controller is used to estimate gait events such as heel strike, stance, push-off, and swing, and to track cadence and weight transfer. The ESP32 also includes a useful feature, ESP-NOW, that can transmit data I coded to compare left and right before giving a cue.

```mermaid
flowchart TB
    LI["Left insole<br/>18 pressure points"] -->|Bluetooth LE| L["Left ESP32<br/>Motion sensing and gait estimation"]
    RI["Right insole<br/>18 pressure points"] -->|Bluetooth LE| R["Right ESP32<br/>Motion sensing and gait estimation"]
    L <-->|ESP-NOW gait summaries| R
    L --> LM["Left sock<br/>8 vibration motors"]
    R --> RM["Right sock<br/>8 vibration motors"]
    L -->|Wi-Fi| LD["Left dashboard<br/>Live readings and CSV recording"]
    R -->|Wi-Fi| RD["Right dashboard<br/>Live readings and CSV recording"]
```

### Reading the feet

| Task | Method |
| --- | --- |
| Detect gait events | Pressure under the heel, under the forefoot, and across the whole insole is compared with fixed thresholds to label each moment as heel strike, stance, push-off, or swing. |
| Time each stride | The controller measures the interval between successive heel strikes of the same foot. Each new interval contributes a quarter of the updated estimate, so one irregular stride cannot swing it far. |
| Track leg orientation | A complementary filter blends the gyroscope’s fast but drifting rotation rate with the accelerometer’s slow but stable reference to gravity, giving roll and pitch. |
| Compare the two feet | Every 50 ms the socks exchange cycle position, total load, and a firmware confidence score. Each compares the phase difference with the expected half-cycle offset. |
| Flag possible freezing | When the gyroscope shows almost no leg rotation for one second, the firmware flags a possible freeze. Standing still produces the same signal, so the flag is a prompt, not a diagnosis. |

The [gait-detection walkthrough](firmware/gait-detection.md) shows the pressure thresholds and stride timing in code, along with their known limits.

### Delivering cues

The eight motors on each sock sit in two 2-by-2 grids, one on the front of the lower leg and one on the back. A cue is a timed sequence of steps, each naming which motors run, how strongly, and for how long. The [motor driver](firmware/lib/Motor/Motor.cpp) advances these steps on a timer, so the controller keeps reading the insole while a cue plays.

<img src="media/sock-motor-layout.jpg" alt="Black zip-up compression sock with the controller box at the top and four motor positions stitched in purple thread, two high and two low on either side of the zip" width="300">

*Four of one sock’s eight motors, stitched in place on the front of the leg.*

I used half a stride cycle as the reference for alternating steps. When the user's feet drift far enough from that offset, the firmware can send a 90 ms pulse. The system double-checks before releasing that cue: the timing estimate is confident, and the other sock’s data are recent. The six walking logs below had unreliable motion readings, so the timing of the cue still needs to be verified during walking.

The dashboard switches each sock between two modes. In the first, the sock only sounds the freeze alarm. In closed-loop mode, the firmware measures phase error relative to the expected half-cycle offset. When that deviation reaches 0.12 of a cycle, it sends a 90 ms pulse to one motor bank; pulse strength increases with the error. The cue path also requires fresh data from the other sock, phase confidence of at least 0.70, a stability score of at least 0.55, and 0.7 seconds between pulses.

The dashboard also shows an experimental distance estimate based on phase separation and a configured stride length. The joint freeze flag uses this estimate as a heuristic. The rhythm cue uses the separate timing error relative to the expected half-cycle offset.

### The controller enclosure

I designed a 3D-printed housing for the battery, switches, and ESP32 controller. When the components did not fit as expected, I remeasured them and revised the model. For the 3D design, I added a snap-fit lid so I could reopen the housing while testing.

<img src="media/enclosure-cad.jpg" alt="SolidWorks model of the controller base, with slots for the board and an upright battery holder, shown on a laptop screen" width="360">

*The controller base in SolidWorks.*

### Supporting work

Insole data arrive over Bluetooth in 39-byte frames. The parser checks each frame’s checksum and, when one fails, searches for the next frame header rather than discarding the stream.

To provide more comprehensive feedback for the user, I decided to program the vibrating modules to deliver spatial patterns that sweep along or rotate around the leg. I also built a browser dashboard that can display live readings and record them to CSV for analysis.

<img src="media/pressure-readout.jpg" alt="Smart Sock dashboard displaying raw values for all 18 pressure points, with bars for front and heel ratio" width="560">

*The dashboard shows the 18 raw readings for one foot and the share of load on the forefoot (19%) and heel (45%). The ratios need not sum to 100%, because the midfoot points belong to neither group.*

The [full firmware](firmware/README.md) is in this repository.

## What I tested

### Gait events compared with video

I recorded videos of my testing and marked when the heel touched down, the forefoot took weight, and the foot lifted based on the timestamps. I also compared those events with the pressure magnitudes under the foot during straight walking and slow, short steps. I documented 1,558 matches out of 1,596 labeled events, with 38 misses and 56 extra detections.

These counts are preliminary. The workbook lists a 50 ms matching window and reports maximum timing errors of 68–123 ms. The [dashboard logs](data/README.md) record snapshots about every half second. Reproducing the match count at a stated tolerance requires the original event timestamps from both the video and firmware.

### Walking tasks and the freeze flag

After completing the prototype, I ran experiments in various walking forms: straight walking, short steps, starting and stopping, turning, and stepping over a simulated threshold. I recorded pressure and motion data from both feet through the dashboard.

<img src="media/simulated-threshold-trial.jpg" alt="Both Smart Socks worn while stepping past a cardboard box used as a simulated threshold" width="560">

*The simulated-threshold task, with a box standing in for a doorway sill.*

When I looked through the six walking logs, the pressure readings changed, but the two gyroscope readings used by the freeze rule stayed fixed at 5.74°/s and −0.88°/s. The sum of their absolute values was 6.62°/s. My firmware flags a possible freeze when that sum stays below 10°/s for more than one second, so all 769 logged samples were flagged. This helped me trace the result back to the motion readings. I still need reliable motion data to evaluate the freeze rule during walking.

The [straight-walking log](data/README.md) shows the pressure readings and the freeze flag. These recordings leave the freeze detector and rhythm cues unvalidated during walking.

<img src="media/straight-walk-sensor-trace.png" alt="Straight-walking log with 86 dashboard records. Heel and forefoot pressure change throughout the trial. The combined gyroscope reading stays fixed at 6.62 degrees per second, below the 10 degree per second freeze threshold." width="760">

*In this straight-walking trial, the share of pressure on the heel and forefoot changed while the combined gyroscope reading stayed at 6.62°/s. The same values recorded from the gyroscope showed up in all six trials, and all 769 samples were labeled as Freeze!*

### Cue recognition

When I first mounted the vibrational motors on the outside of the sock, I tested the software and everything was working. The firmware fired up the motors in the right order and at the right time. However, when I later decided to put it on, I could barely feel the cues.

Then I decided to sew the motors to the inside of the sock. With the motors against my skin, I could feel the cues more clearly.

That moment changed the way I think when tackling real-world problems. Instead of asking whether the system did exactly what I programmed it to do, I now ask if it does what the user pragmatically needs.

I also checked whether a wearer could tell the cues apart. The current clockwise sequence crosses between rows instead of tracing a loop around the leg, which can make the direction of the rotating cue harder to follow.

Finding out whether the sock detects freezing, and whether its cues help anyone walk, would need trials with people who experience freezing of gait.

[Back to all projects](../README.md)
