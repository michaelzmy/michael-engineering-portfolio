# AI Assist Cane code

[The host client](pc_client_main.py) and [the Raspberry Pi program](raspi_client_main.py) run the integrated prototype together. [The circle detection demo](script2.py) runs independently with a camera and shows the image processing used for the contact sensor.

| Script | Setup |
| --- | --- |
| `pc_client_main.py` | Python with OpenCV, NumPy, and Ultralytics. Run from the directory containing the paving model `best.pt` and the obstacle model `yolov8n.pt`. Pass `--pi-host` with the Pi address or hostname. |
| `raspi_client_main.py` | Raspberry Pi with two cameras and the prototype's speech and LED hardware. The script uses OpenCV, NumPy, `smbus`, and `spidev`. |
| `script2.py` | Python with OpenCV and NumPy, plus a camera that can see the optical sensor. The script uses camera index 0. |

Start the Pi program, then run the host client on the same prototype network. The host receives the ground camera stream and sends guidance commands back to the Pi. The model files are separate from this source sample.

The host takes a `--pi-host` argument for the device address. When an obstacle blocks the path, the host sends the dedicated blockage warning first. For contact without blockage, it sends a caution. When neither rule applies and paving is visible, it sends steering guidance.

The host script defaults to a paving detection confidence threshold of **0.5**. The reported vision experiment used **0.7** for the 95-of-99 result.

The network client uses Python pickle to read frames from the matching Pi, so use this pair only on a trusted prototype network. Verify the complete device setup on hardware.

[Back to AI Assist Cane](../README.md)
