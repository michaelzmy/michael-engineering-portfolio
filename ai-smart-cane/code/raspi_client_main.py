import socket
import cv2
import pickle
import struct
import time
import threading
import smbus
import spidev
import numpy as np


def find_working_cameras(max_index=8, warmup_frames=2):
    """
    Return camera indices below max_index that can capture a frame.
    Use the V4L2 backend to avoid GStreamer errors.
    """
    working = []
    for i in range(max_index):
        # Open the camera with the V4L2 backend.
        cap = cv2.VideoCapture(i, cv2.CAP_V4L2)

        if not cap.isOpened():
            cap.release()
            continue

        ok = False
        try:
            for _ in range(warmup_frames):
                ret, _ = cap.read()
                if ret:
                    ok = True
                    break
        except:
            pass

        cap.release()
        if ok:
            working.append(i)

    return working


# LED and speech hardware
class StatusLight:
    def __init__(self, led_count=20, led_pin=10, brightness=100):
        self.led_count = led_count
        self.brightness = int(brightness) / 255.0
        self.spi = spidev.SpiDev()
        try:
            self.spi.open(0, 0)
            self.spi.max_speed_hz = 6400000
        except Exception as e:
            print(f"LED Init Failed: {e}")
            self.spi = None
        self.bit_patterns = [0xC0, 0xF8]
        self.clear()

    def _color_to_spi_bytes(self, color_val):
        val = int(color_val * self.brightness)
        spi_data = []
        for i in range(7, -1, -1):
            bit = (val >> i) & 1
            spi_data.append(self.bit_patterns[bit])
        return spi_data

    def show_buffer(self, buffer):
        if not self.spi: return
        tx_data = []
        for r, g, b in buffer:
            tx_data.extend(self._color_to_spi_bytes(g))
            tx_data.extend(self._color_to_spi_bytes(r))
            tx_data.extend(self._color_to_spi_bytes(b))
        try:
            self.spi.xfer2(tx_data)
            time.sleep(0.0001)
        except:
            pass

    def color_wipe(self, r, g, b, wait_ms=50):
        if not self.spi: return
        buffer = [(0, 0, 0)] * self.led_count
        for i in range(self.led_count):
            buffer[i] = (r, g, b)
            self.show_buffer(buffer)
            time.sleep(wait_ms / 1000.0)

    def set_color(self, r, g, b):
        if not self.spi: return
        buffer = [(r, g, b)] * self.led_count
        self.show_buffer(buffer)

    def clear(self):
        self.set_color(0, 0, 0)


class SpeechSynthesizer:
    def __init__(self, bus_id=1, addr=0x30):  # Use the configured I2C address for the speech module.
        self.i2c_addr = addr
        self.bus = None
        try:
            self.bus = smbus.SMBus(bus_id)
        except Exception as e:
            print(f"Could not open the I2C bus: {e}")
            return

        # Give the hardware time to initialize.
        time.sleep(0.5)

        print(f"Initializing speech module at address 0x{self.i2c_addr:02X}.")

        # Wait for idle status 0x4F after each configuration command.
        try:
            self.speak_cmd('h', 2)  # Set word pronunciation mode with [h2].
            self.wait_idle()  # Wait for the speech chip to finish processing.

            self.speak_cmd('f', 1)  # Use the normal synthesis style with [f1].
            self.wait_idle()

            self.speak_cmd('v', 10)  # Set maximum volume with [v10].
            self.wait_idle()

            # Select the Xiaoping voice with [m53].
            self.speak_cmd('m', 53)
            self.wait_idle()

            print("Speech module configured for word pronunciation.")
        except Exception as e:
            print(f"Could not configure the speech module: {e}")

    def I2C_WriteBytes(self, data):
        if self.bus is None: return
        try:
            for ch in data:
                self.bus.write_byte(self.i2c_addr, ch)
                # Pause after each byte to keep communication stable.
                time.sleep(0.01)
        except Exception as e:
            print(f"Write I2C Error: {e}")

    def get_status(self):
        if self.bus is None: return 0x00
        # Request the speech chip status.
        cmd_ask_state = [0xfd, 0x00, 0x01, 0x21]
        try:
            self.I2C_WriteBytes(cmd_ask_state)
            time.sleep(0.02)  # Wait for the chip to prepare the status byte.
            return self.bus.read_byte(self.i2c_addr)
        except:
            return 0x00

    def wait_idle(self):
        """
        Poll the speech chip until its status is 0x4F (idle).
        """
        start_time = time.time()
        while self.get_status() != 0x4F:
            time.sleep(0.02)  # Pause between polls to reduce I2C traffic.
            if time.time() - start_time > 2.0:  # Stop polling after two seconds.
                print("Timed out waiting for the speech chip to become idle.")
                break

    def speak(self, text, encoding='gb2312'):
        if self.bus is None: return
        print(f"Speaking: {text}")
        try:
            # Encode text for the speech chip.
            str_bytes = text.encode(encoding)
            size = len(str_bytes) + 2

            # Packet header: start byte, length, text command, and GB2312 format.
            header = [0xfd, size >> 8, size & 0x00ff, 0x01, 0x00]

            self.I2C_WriteBytes(header)
            self.I2C_WriteBytes(str_bytes)

            # Wait for playback to finish so the next command is accepted.
            self.wait_idle()
        except Exception as e:
            print(f"Speech playback failed: {e}")

    def speak_cmd(self, cmd_char, num):
        """Send a speech control command such as [h2]."""
        if num != -1:
            cmd_str = f"[{cmd_char}{num}]"
        else:
            cmd_str = f"[{cmd_char}]"

        # Send control commands using the same text packets as speech.
        self.speak(cmd_str)
        if num != -1:
            cmd_str = f"[{cmd_char}{num}]"
        else:
            cmd_str = f"[{cmd_char}]"

        # Send the control command as text.
        self.speak(cmd_str)


# Dual-camera server
class CameraServer:
    def __init__(self, host='0.0.0.0', video_port=8000, cmd_port=8001):
        self.host = host
        self.video_port = video_port
        self.cmd_port = cmd_port

        # Initialize hardware.
        self.voice = SpeechSynthesizer()
        self.led = StatusLight(led_count=20)
        self.is_running = False

        # Locks for shared hardware.
        self.hardware_lock = threading.Lock()

        # Camera indices
        self.camA_index = None  # Camera streamed to the PC.
        self.camB_index = None  # Camera used for local circle detection.

        # Map detected object names to labels for spoken alerts.
        self.obstacle_names_cn = {
            'person': 'person',
            'bicycle': 'bicycle',
            'car': 'car',
            'motorcycle': 'motorcycle',
            'bus': 'bus',
            'truck': 'truck',
            'dog': 'dog',
            'cat': 'cat',
            'backpack': 'backpack',
            'handbag': 'handbag',
            'suitcase': 'suitcase',
            'object': 'object'  # Generic object label.
        }

    def safe_speak(self, text):
        """Play a spoken alert under the speech lock."""
        with self.hardware_lock:
            self.voice.speak(text)

    def safe_led(self, r, g, b):
        """Set the LED color under the LED lock."""
        with self.hardware_lock:
            self.led.set_color(r, g, b)

    def start(self):
        self.is_running = True
        print("System Starting....")

        # Find cameras that can capture frames.
        cams = find_working_cameras(max_index=8, warmup_frames=3)
        print("Detected working cameras:", cams)

        if len(cams) < 2:
            print("ERROR: Need 2 cameras, but found:", cams)
            self.safe_led(255, 0, 0)
            self.safe_speak("camera error")
            self.is_running = False
            return

        # Choose which detected camera streams video and which detects circles.
        print("Swapping camera roles...")
        self.camA_index = cams[1]  # Stream from the second detected camera.
        self.camB_index = cams[0]  # Detect circles with the first detected camera.

        print(f"[Camera Assign] Cam A (Stream) index = {self.camA_index}, Cam B (Detect) index = {self.camB_index}")
        self.safe_led(0, 0, 255)  # Use blue as the startup indicator.

        # Camera A video stream thread.
        video_thread = threading.Thread(target=self._run_video_server)
        video_thread.daemon = True
        video_thread.start()

        # Camera B local detection thread.
        detect_thread = threading.Thread(target=self._run_local_circle_detection)
        detect_thread.daemon = True
        detect_thread.start()

        # Command receiver thread.
        cmd_thread = threading.Thread(target=self._run_command_server)
        cmd_thread.daemon = True
        cmd_thread.start()

        print(f"Server started. Listening on video and command ports {self.video_port}/{self.cmd_port}.")
        self.safe_speak("System initialized")

        while self.is_running:
            time.sleep(1)

    # Camera A video stream
    def _run_video_server(self):
        server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            server_socket.bind((self.host, self.video_port))
            server_socket.listen(5)

            while self.is_running:
                client_socket, addr = server_socket.accept()
                print(f"[Cam A] PC connected: {addr}")
                self._handle_video_client(client_socket)
        except Exception as e:
            print(f"[Cam A] Video service error: {e}")

    def _handle_video_client(self, client_socket):
        # Open the camera with the V4L2 backend.
        camera = cv2.VideoCapture(self.camA_index, cv2.CAP_V4L2)
        camera.set(3, 320)
        camera.set(4, 240)

        try:
            while self.is_running and camera.isOpened():
                ret, frame = camera.read()
                if not ret: break

                # Send video frames without overlays.
                _, encoded = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
                data = pickle.dumps(encoded)
                client_socket.sendall(struct.pack("Q", len(data)) + data)
        except:
            print("[Cam A] Video stream disconnected.")
        finally:
            camera.release()
            client_socket.close()

    # Camera B circle detection
    def _run_local_circle_detection(self):
        print("[Cam B] Starting the circle detection camera.")

        cam_index = self.camB_index
        print(f"[Cam B] Camera index: {cam_index}")

        # Open the camera with the V4L2 backend.
        cap = cv2.VideoCapture(cam_index, cv2.CAP_V4L2)

        if not cap.isOpened():
            print(f"[Cam B] Could not open camera {cam_index}.")
            return

        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

        # Image-processing and detection settings.
        CLAHE_CLIP = 3.0
        MIN_RADIUS = 187
        MAX_RADIUS = 300
        PARAM_1 = 25
        PARAM_2 = 35
        clahe = cv2.createCLAHE(clipLimit=CLAHE_CLIP, tileGridSize=(8, 8))

        last_detect_time = 0
        cooldown = 3.0  # Wait at least three seconds between spoken cues.

        print("[Cam B] Circle detection is running.")

        while self.is_running:
            ret, frame = cap.read()
            if not ret:
                time.sleep(1)
                continue

            # Preprocess the camera frame.
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            enhanced = clahe.apply(gray)
            blurred = cv2.GaussianBlur(enhanced, (11, 11), 0)

            # Detect circles with the Hough Circle Transform.
            circles = cv2.HoughCircles(
                blurred,
                cv2.HOUGH_GRADIENT,
                dp=1.2,
                minDist=100,
                param1=PARAM_1,
                param2=PARAM_2,
                minRadius=MIN_RADIUS,
                maxRadius=MAX_RADIUS
            )

            # Provide feedback for a new detection.
            if circles is not None:
                if time.time() - last_detect_time > cooldown:
                    print(f"[Cam B] Detected circles: {len(circles[0])}")
                    self.safe_led(255, 0, 0)  # Show red during the detection cue.
                    self.safe_speak("detect circle")
                    self.safe_led(255, 255, 255)  # Restore white.
                    last_detect_time = time.time()

            time.sleep(0.05)

        cap.release()

    # Command service
    def _run_command_server(self):
        cmd_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        cmd_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)

        try:
            cmd_socket.bind((self.host, self.cmd_port))
            cmd_socket.listen(5)

            while self.is_running:
                client_socket, addr = cmd_socket.accept()
                print(f"[Command] PC connected: {addr}")
                while True:
                    try:
                        data = client_socket.recv(1024)
                        if not data: break
                        cmd = data.decode('utf-8').strip()
                        self._handle_command(cmd)
                    except Exception as e:
                        print(f"[Command] Receive error: {e}")
                        break
                client_socket.close()
                print("[Command] PC disconnected.")
        except Exception as e:
            print(f"[Command] Service error: {e}")

    def _handle_command(self, cmd):
        """
        Handle a received command.
        Supported commands:
        - "left" and "right" for steering.
        - "warning" for a blocked tactile path.
        - "obstacle" followed by a label, such as "obstacle bicycle".
        - "careful" followed by a label, such as "careful person".
        """
        print(f"Received command: {cmd}")
        cmd_lower = cmd.lower().strip()
        parts = cmd_lower.split(maxsplit=1)  # Split off the command name and keep the rest as its argument.

        main_cmd = parts[0] if parts else ""
        extra_info = parts[1] if len(parts) > 1 else ""

        # Steering commands
        if main_cmd == "left":
            self.safe_led(255, 255, 0)  # Show yellow during the steering cue.
            self.safe_speak("Left")
            self.safe_led(255, 255, 255)  # Restore white.

        elif main_cmd == "right":
            self.safe_led(255, 255, 0)  # Show yellow during the steering cue.
            self.safe_speak("Right")
            self.safe_led(255, 255, 255)  # Restore white.

        # Blocked-path warning
        elif main_cmd == "warning":
            self.safe_led(255, 0, 0)  # Show red during the blockage warning.
            self.safe_speak("blocked")
            self.safe_led(255, 255, 255)

        # Obstacle warning
        elif main_cmd == "obstacle":
            self.safe_led(255, 165, 0)  # Show orange during the obstacle warning.

            # Read the obstacle type from the command.
            if extra_info:
                obstacle_type = extra_info.strip()
                cn_name = self.obstacle_names_cn.get(obstacle_type, "obstacle")
                speech_text = f"Warning, {cn_name}."
            else:
                speech_text = "Warning, obstacle ahead."

            self.safe_speak(speech_text)
            self.safe_led(255, 255, 255)

        # Contact warning
        elif main_cmd == "careful":
            self.safe_led(255, 100, 0)  # Show bright orange during the contact warning.

            # Read the obstacle type from the command.
            if extra_info:
                obstacle_type = extra_info.strip()
                cn_name = self.obstacle_names_cn.get(obstacle_type, "obstacle")
                speech_text = f"Careful, {cn_name}."
            else:
                speech_text = "careful"

            self.safe_speak(speech_text)
            self.safe_led(255, 255, 255)
            print(f"[Command] Played contact warning: {speech_text}")

        # Unknown command
        else:
            print(f"[Command] Unrecognized command: {cmd}")

    def stop(self):
        self.is_running = False
        try:
            self.led.clear()
        except:
            pass


# Program entry point
def main():
    def get_local_ip():
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect(('8.8.8.8', 80))
            ip = s.getsockname()[0]
            return ip
        except:
            return '127.0.0.1'

    print("AI Assist Cane: Raspberry Pi navigation server")
    print(f"Local IP address: {get_local_ip()}")
    print("Connect both cameras before starting.")
    print("Supported commands:")
    print("  - left/right: steering prompts")
    print("  - warning: blocked tactile path")
    print("  - obstacle [type]: obstacle warning")
    print("  - careful [type]: contact warning")

    server = CameraServer()
    try:
        server.start()
    except KeyboardInterrupt:
        print("\nInterrupted by user.")
        server.stop()
        print("Raspberry Pi server exited.")


if __name__ == "__main__":
    main()