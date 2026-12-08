# PC client for the AI Assist Cane.
import argparse
import socket
import cv2
import pickle
import struct
import threading
import time
import numpy as np
from ultralytics import YOLO


# Voice commands
class VoiceCommander:
    def __init__(self, server_ip, cmd_port=8001):
        self.server_ip = server_ip
        self.cmd_port = cmd_port
        self.sock = None
        self.last_speak_time = 0
        self.speak_interval = 3.5  # Repeat steering prompts no more than once every 3.5 seconds.
        self.connected = False

        # Use separate cooldowns for warnings and steering prompts.
        self.last_warning_time = 0
        self.warning_interval = 1.8  # Blockage warning cooldown in seconds.

        # Obstacle announcement cooldown
        self.last_obstacle_time = 0
        self.obstacle_interval = 3.0  # Obstacle announcement cooldown in seconds.

        # Contact warning cooldown
        self.last_careful_time = 0
        self.careful_interval = 2.5  # Contact warning cooldown in seconds.

    def connect(self, retry=True, retry_interval=3):
        """
        Connect to the Raspberry Pi command port.
        Args:
            retry: Keep trying until the connection succeeds.
            retry_interval: Time between attempts in seconds.
        """
        attempt = 0
        while True:
            attempt += 1
            try:
                self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                self.sock.settimeout(3)
                self.sock.connect((self.server_ip, self.cmd_port))
                self.connected = True
                print(f"Voice command channel connected ({self.server_ip}:{self.cmd_port})")
                return True
            except Exception as e:
                print(f"Voice command connection failed on attempt {attempt}: {e}")
                self.connected = False
                if not retry:
                    return False
                print(f"Retrying in {retry_interval} seconds.")
                time.sleep(retry_interval)

    def send_command(self, deviation):
        """
        Send a steering command based on the horizontal offset.
        Args:
            deviation: Frame center x-coordinate minus the paving center x-coordinate.
        Command mapping:
            A positive offset (paving on the left) sends "left".
            A negative offset (paving on the right) sends "right".
        """
        if not self.connected or self.sock is None:
            return

        current_time = time.time()
        # Check the cooldown before repeating a prompt.
        if current_time - self.last_speak_time < self.speak_interval:
            return

        command = None
        threshold = 60  # Minimum offset in pixels before a steering prompt.

        if deviation > threshold:
            # Prompt left when the paving is left of the frame center.
            command = "left"
            print(f"Paving is {deviation:.1f} pixels left of center. Sending left command.")
        elif deviation < -threshold:
            # Prompt right when the paving is right of the frame center.
            command = "right"
            print(f"Paving is {abs(deviation):.1f} pixels right of center. Sending right command.")

        if command:
            try:
                self.sock.sendall(command.encode('utf-8'))
                self.last_speak_time = current_time
            except Exception as e:
                print(f"Voice command connection lost: {e}")
                self.connected = False
                # Reconnect after losing the command connection.
                try:
                    self.sock.close()
                except:
                    pass
                print("Reconnecting to the voice command channel.")
                self.connect(retry=True, retry_interval=2)

    def send_warning(self):
        """Send a warning when an object blocks the tactile paving."""
        if not self.connected or self.sock is None:
            return

        current_time = time.time()
        if current_time - self.last_warning_time < self.warning_interval:
            return

        try:
            self.sock.sendall(b"warning")
            self.last_warning_time = current_time
            print("Tactile paving is blocked. Sending Warning command.")
        except Exception as e:
            print(f"Could not send the blockage warning: {e}")
            self.connected = False
            try:
                self.sock.close()
            except:
                pass
            print("Reconnecting to the voice command channel.")
            self.connect(retry=True, retry_interval=2)

    # Obstacle alerts with object names
    def send_obstacle_alert(self, obstacle_names):
        """
        Send an obstacle alert.
        Args:
            obstacle_names: List of object names, such as "bicycle" and "person".
        The command can be "obstacle bicycle" or "obstacle person bicycle".
        """
        if not self.connected or self.sock is None:
            return

        current_time = time.time()
        # Use the dedicated obstacle cooldown.
        if current_time - self.last_obstacle_time < self.obstacle_interval:
            return

        if not obstacle_names:
            return

        try:
            # Build the obstacle command with the detected object names.
            # Examples: "obstacle bicycle" and "obstacle person".
            obstacle_str = " ".join(obstacle_names[:2])  # Include up to two object names.
            command = f"obstacle {obstacle_str}"

            self.sock.sendall(command.encode('utf-8'))
            self.last_obstacle_time = current_time
            print(f"Obstacle detected. Sending command: {command}")
        except Exception as e:
            print(f"Could not send the obstacle command: {e}")
            self.connected = False
            try:
                self.sock.close()
            except:
                pass
            print("Reconnecting to the voice command channel.")
            self.connect(retry=True, retry_interval=2)

    # Contact warnings
    def send_careful_obstacle(self, obstacle_names):
        """
        Warn when an obstacle touches the tactile paving.
        Args:
            obstacle_names: Names of objects touching the tactile paving.
        Example commands: "careful obstacle" and "careful bicycle".
        """
        if not self.connected or self.sock is None:
            return

        current_time = time.time()
        # Use the dedicated contact warning cooldown.
        if current_time - self.last_careful_time < self.careful_interval:
            return

        if not obstacle_names:
            return

        try:
            # Build the careful command with the detected object name.
            obstacle_str = " ".join(obstacle_names[:1])  # Include only the first object name.
            command = f"careful {obstacle_str}"

            self.sock.sendall(command.encode('utf-8'))
            self.last_careful_time = current_time
            print(f"Obstacle touches the tactile paving. Sending command: {command}")
        except Exception as e:
            print(f"Could not send the contact warning: {e}")
            self.connected = False
            try:
                self.sock.close()
            except:
                pass
            print("Reconnecting to the voice command channel.")
            self.connect(retry=True, retry_interval=2)

    def close(self):
        if self.sock:
            try:
                self.sock.close()
            except:
                pass


# Camera stream client
class CameraClient:
    def __init__(self, server_ip, server_port=8000):
        self.server_ip = server_ip
        self.server_port = server_port
        self.client_socket = None
        self.is_running = False
        self.current_frame = None
        self.frame_lock = threading.Lock()

    def connect(self, retry=True, retry_interval=3):
        """
        Connect to the Raspberry Pi video port.
        Args:
            retry: Keep trying until the connection succeeds.
            retry_interval: Time between attempts in seconds.
        """
        attempt = 0
        while True:
            attempt += 1
            try:
                self.client_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                self.client_socket.settimeout(5)
                self.client_socket.connect((self.server_ip, self.server_port))
                print(f"Video channel connected ({self.server_ip}:{self.server_port})")
                return True
            except Exception as e:
                print(f"Video connection failed on attempt {attempt}: {e}")
                if not retry:
                    return False
                print(f"Retrying in {retry_interval} seconds.")
                time.sleep(retry_interval)

    def start_receive(self):
        if self.client_socket is None:
            return False
        self.is_running = True
        receive_thread = threading.Thread(target=self._receive_frames)
        receive_thread.daemon = True
        receive_thread.start()
        return True

    def _receive_frames(self):
        data = b""
        payload_size = struct.calcsize("Q")
        while self.is_running:
            try:
                while len(data) < payload_size:
                    packet = self.client_socket.recv(4096)
                    if not packet: return
                    data += packet
                packed_msg_size = data[:payload_size]
                data = data[payload_size:]
                msg_size = struct.unpack("Q", packed_msg_size)[0]
                while len(data) < msg_size:
                    data += self.client_socket.recv(4096)
                frame_data = data[:msg_size]
                data = data[msg_size:]

                # Deserialize the video frame.
                encoded_frame = pickle.loads(frame_data)
                frame = cv2.imdecode(encoded_frame, cv2.IMREAD_COLOR)

                if frame is not None:
                    with self.frame_lock:
                        self.current_frame = frame.copy()
            except Exception as e:
                print(f"Video stream interrupted: {e}")
                break
        self.is_running = False

    def get_frame(self):
        with self.frame_lock:
            if self.current_frame is not None:
                return self.current_frame.copy()
        return None

    def stop(self):
        self.is_running = False
        if self.client_socket:
            try:
                self.client_socket.close()
            except:
                pass


# Tactile paving detection
class BlindPathSegmentationCamera:
    def __init__(self, model_path, target_classes=None, conf_thres=0.5, iou_thres=0.45):
        # Trained tactile-paving segmentation model.
        self.model = YOLO(model_path)
        self.conf_thres = conf_thres
        self.iou_thres = iou_thres
        self.target_classes = target_classes if target_classes else []

        # Obstacle detector pretrained on COCO.
        self.obstacle_model = YOLO('yolov8n.pt')

        # Select obstacle categories by COCO class ID.
        self.obstacle_classes = {
            0: 'person',
            1: 'bicycle',
            2: 'car',
            3: 'motorcycle',
            5: 'bus',
            7: 'truck',
            16: 'dog',
            17: 'cat',
            24: 'backpack',
            26: 'handbag',
            28: 'suitcase',
        }

        # Detection state
        self.frame_center = None
        self.current_path_center = None
        self.current_path_mask = None
        self.is_path_blocked = False
        self.blocked_intersection_area = 0
        self.blocking_obstacles = []  # Names of objects blocking the tactile paving.

        # Contact detection state
        self.is_path_touched = False  # Whether an obstacle touches the tactile paving.
        self.touching_obstacles = []  # Names of objects touching the tactile paving.

        self.line_thickness = 5
        self.min_contour_area = 500

        # Map class IDs to obstacle names.
        if hasattr(self.model, 'names') and self.model.names is not None:
            self.all_class_names = self.model.names
        else:
            self.all_class_names = {0: 'pave'}

        self.target_class_ids = self._get_target_class_ids()

        # Blockage thresholds
        self.block_min_intersection_px = 400
        self.block_min_overlap_ratio = 0.18

        # Contact thresholds are less strict than blockage thresholds.
        self.touch_min_intersection_px = 50  # Minimum overlap in pixels to count as contact.
        self.touch_expansion = 10  # Expand the paving mask by this many pixels to detect nearby contact.

    def _get_target_class_ids(self):
        if not self.target_classes: return []
        target_ids = []
        for class_name in self.target_classes:
            for class_id, name in self.all_class_names.items():
                if class_name.lower() == name.lower():
                    target_ids.append(class_id)
        return target_ids

    def calculate_intersection_center(self, mask, center_line_y):
        """Find the centroid of the paving mask within a horizontal slice."""
        if mask.dtype != np.uint8:
            mask = (mask > 0).astype(np.uint8) * 255
        height, width = mask.shape
        line_mask = np.zeros((height, width), dtype=np.uint8)
        y_start = max(0, center_line_y - self.line_thickness // 2)
        y_end = min(height, center_line_y + self.line_thickness // 2)
        line_mask[y_start:y_end, :] = 255
        intersection = cv2.bitwise_and(mask, line_mask)
        contours, _ = cv2.findContours(intersection, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        if len(contours) == 0: return None, 0
        largest_contour = max(contours, key=cv2.contourArea)
        M = cv2.moments(largest_contour)
        if M["m00"] == 0: return None, 0

        cx = int(M["m10"] / M["m00"])
        cy = int(M["m01"] / M["m00"])
        return (cx, cy), M["m00"]

    def process_frame(self, frame, center_line_y):
        processed_frame = frame.copy()
        height, width = processed_frame.shape[:2]
        self.frame_center = (width // 2, height // 2)

        # Reset detection state for the current frame.
        self.current_path_center = None
        self.current_path_mask = None
        self.is_path_blocked = False
        self.blocked_intersection_area = 0
        self.blocking_obstacles = []

        # Reset contact detection state.
        self.is_path_touched = False
        self.touching_obstacles = []

        # Draw reference lines.
        cv2.line(processed_frame, (0, center_line_y), (width, center_line_y), (0, 255, 255), 1)
        cv2.line(processed_frame, (width // 2, 0), (width // 2, height), (255, 255, 0), 1)
        cv2.circle(processed_frame, self.frame_center, 5, (0, 255, 0), -1)

        # Segment the tactile paving.
        results = self.model.predict(frame, conf=self.conf_thres, iou=self.iou_thres, verbose=False)

        best_area = 0
        best_center = None
        best_path_mask = None

        res0 = results[0]
        boxes = getattr(res0, 'boxes', None)
        masks = getattr(res0, 'masks', None)

        polygon_list = None
        if masks is not None and hasattr(masks, 'xy'):
            polygon_list = masks.xy

        n = len(polygon_list) if polygon_list is not None else (len(boxes) if boxes is not None else 0)

        for i in range(n):
            cls_id = None
            if boxes is not None and hasattr(boxes, 'cls') and len(boxes.cls) > i:
                cls_id = int(boxes.cls[i])

            inst_mask = None
            pts = None

            if polygon_list is not None and len(polygon_list[i]) >= 3:
                pts = np.array(polygon_list[i], np.int32).reshape((-1, 1, 2))
                inst_mask = np.zeros((height, width), dtype=np.uint8)
                cv2.fillPoly(inst_mask, [pts], 255)
            elif boxes is not None and hasattr(boxes, 'xyxy') and len(boxes.xyxy) > i:
                x1, y1, x2, y2 = boxes.xyxy[i].cpu().numpy().astype(int).tolist()
                inst_mask = np.zeros((height, width), dtype=np.uint8)
                cv2.rectangle(inst_mask, (x1, y1), (x2, y2), 255, -1)

            if inst_mask is None:
                continue

            # Check whether any tactile paving was detected.
            if (not self.target_class_ids) or (cls_id in self.target_class_ids):
                if pts is not None:
                    cv2.polylines(processed_frame, [pts], True, (0, 255, 0), 2)
                center, area = self.calculate_intersection_center(inst_mask, center_line_y)
                if center and area > best_area:
                    best_area = area
                    best_center = center
                    best_path_mask = inst_mask

        # Detect obstacles with the pretrained YOLO model.
        obstacle_info = []  # Each entry holds a mask, bounding box, and class name.

        obstacle_results = self.obstacle_model.predict(
            frame,
            conf=0.4,
            classes=list(self.obstacle_classes.keys()),
            verbose=False
        )

        if len(obstacle_results) > 0:
            obs_res = obstacle_results[0]
            obs_boxes = getattr(obs_res, 'boxes', None)

            if obs_boxes is not None:
                for j in range(len(obs_boxes)):
                    x1, y1, x2, y2 = obs_boxes.xyxy[j].cpu().numpy().astype(int).tolist()
                    cls_id = int(obs_boxes.cls[j])
                    conf = float(obs_boxes.conf[j])

                    # Create an obstacle mask from the bounding box.
                    obs_mask = np.zeros((height, width), dtype=np.uint8)
                    cv2.rectangle(obs_mask, (x1, y1), (x2, y2), 255, -1)

                    # Store the obstacle detection.
                    class_name = self.obstacle_classes.get(cls_id, 'object')
                    obstacle_info.append((obs_mask, (x1, y1, x2, y2), class_name))

                    # Draw the obstacle bounding box in red.
                    cv2.rectangle(processed_frame, (x1, y1), (x2, y2), (0, 0, 255), 2)

                    # Show the obstacle class and confidence.
                    label = f"{class_name} {conf:.2f}"
                    cv2.putText(processed_frame, label, (x1, y1 - 10),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)

        # Find the path center and check for contact or blockage.
        if best_center:
            self.current_path_center = best_center
            self.current_path_mask = best_path_mask
            cv2.circle(processed_frame, best_center, 8, (0, 0, 255), -1)
            cv2.line(processed_frame, best_center, self.frame_center, (255, 0, 0), 2)

            # The overlay takes path center minus frame center. Steering uses the opposite sign.
            diff = best_center[0] - self.frame_center[0]
            cv2.putText(processed_frame, f"Diff: {diff}", (best_center[0], best_center[1] - 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

            # Check whether any obstacles touch or block the paving.
            if best_path_mask is not None and len(obstacle_info) > 0:
                path_area = max(1, cv2.countNonZero(best_path_mask))

                # Expand the paving mask for contact detection.
                kernel = np.ones((self.touch_expansion, self.touch_expansion), np.uint8)
                expanded_path_mask = cv2.dilate(best_path_mask, kernel, iterations=1)

                blocked = False
                touched = False
                best_intersection = 0

                # Check each obstacle for contact and blockage.
                for obs_mask, bbox, obs_name in obstacle_info:
                    obs_area = max(1, cv2.countNonZero(obs_mask))

                    # Measure overlap with the original paving mask for blockage.
                    inter = cv2.bitwise_and(best_path_mask, obs_mask)
                    inter_area = cv2.countNonZero(inter)
                    overlap_ratio = inter_area / float(obs_area)

                    # Measure overlap with the expanded mask for contact.
                    touch_inter = cv2.bitwise_and(expanded_path_mask, obs_mask)
                    touch_area = cv2.countNonZero(touch_inter)

                    if inter_area > best_intersection:
                        best_intersection = inter_area

                    # Check contact before applying the stricter blockage criteria.
                    if touch_area >= self.touch_min_intersection_px:
                        touched = True
                        if obs_name not in self.touching_obstacles:
                            self.touching_obstacles.append(obs_name)

                        # Mark contact with an orange outline.
                        x1, y1, x2, y2 = bbox
                        cv2.rectangle(processed_frame, (x1, y1), (x2, y2), (0, 165, 255), 3)

                    # Check whether the object blocks the paving.
                    if inter_area >= self.block_min_intersection_px and overlap_ratio >= self.block_min_overlap_ratio:
                        blocked = True
                        if obs_name not in self.blocking_obstacles:
                            self.blocking_obstacles.append(obs_name)

                self.is_path_touched = touched
                self.is_path_blocked = blocked
                self.blocked_intersection_area = int(best_intersection)

                # Display the current detection status.
                if touched:
                    cv2.putText(processed_frame, "TOUCHED!", (20, 80),
                                cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 165, 255), 3)
                    obstacle_text = ", ".join(self.touching_obstacles)
                    cv2.putText(processed_frame, f"Touch: {obstacle_text}", (20, 115),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 165, 255), 2)

                if blocked:
                    cv2.putText(processed_frame, "BLOCKED!", (20, 150),
                                cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 3)
                    cv2.putText(processed_frame, f"InterArea:{best_intersection}", (20, 185),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
                    obstacle_text = ", ".join(self.blocking_obstacles)
                    cv2.putText(processed_frame, f"Block: {obstacle_text}", (20, 220),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

        # Show the number of detected obstacles.
        if len(obstacle_info) > 0:
            cv2.putText(processed_frame, f"Obstacles: {len(obstacle_info)}",
                        (20, 255), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 165, 255), 2)

        return processed_frame


# Display and control loop
def display_blind_path_detection(client, detector, commander, display_mode="both"):
    cv2.namedWindow('Smart Blind Path System', cv2.WINDOW_NORMAL)
    cv2.resizeWindow('Smart Blind Path System', 1000, 600)

    fps = 0
    frame_count = 0
    start_time = time.time()

    print("Processing video and sending guidance commands.")
    print("Press q to quit.")

    while client.is_running:
        frame = client.get_frame()

        if frame is not None:
            height, width = frame.shape[:2]
            center_line_y = int(height * 0.4)

            # Process the frame and detect paving and obstacles.
            processed_frame = detector.process_frame(frame, center_line_y)

            # Send voice commands in priority order.
            if detector.current_path_center is not None:
                raw_deviation = detector.frame_center[0] - detector.current_path_center[0]

                # A blocked path also meets the contact rule, so check blockage first.
                if detector.is_path_blocked:
                    commander.send_warning()
                elif detector.is_path_touched and detector.touching_obstacles:
                    commander.send_careful_obstacle(detector.touching_obstacles)
                else:
                    commander.send_command(raw_deviation)
            else:
                # A stop or search command could be added when no paving is detected.
                pass

            # Calculate frames per second.
            frame_count += 1
            if time.time() - start_time >= 1.0:
                fps = frame_count / (time.time() - start_time)
                frame_count = 0
                start_time = time.time()

            cv2.putText(processed_frame, f"FPS: {fps:.1f}", (20, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)

            # Display the annotated frame.
            if display_mode == "both":
                combined = np.hstack((frame, processed_frame))
                cv2.imshow('Smart Blind Path System', combined)
            else:
                cv2.imshow('Smart Blind Path System', processed_frame)

            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
        else:
            time.sleep(0.01)

    cv2.destroyAllWindows()


# Network discovery
def scan_network():
    print("Searching the local network for a Raspberry Pi on port 8000.")
    import netifaces
    try:
        gws = netifaces.gateways()
        interface = gws['default'][netifaces.AF_INET][1]
        ip_info = netifaces.ifaddresses(interface)[netifaces.AF_INET][0]
        ip_parts = ip_info['addr'].split('.')
        base_ip = f"{ip_parts[0]}.{ip_parts[1]}.{ip_parts[2]}."
    except:
        base_ip = "192.168.1."
        print(f"Could not determine the subnet. Using {base_ip}0/24.")

    for i in range(1, 255):
        target_ip = f"{base_ip}{i}"
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.settimeout(0.05)
        if s.connect_ex((target_ip, 8000)) == 0:
            print(f"Found device at {target_ip}.")
            s.close()
            return target_ip
        s.close()
    print("No device found.")
    return None


# Program entry point
def main():
    """Run the PC client."""
    # Client configuration
    parser = argparse.ArgumentParser(description="Run the AI Assist Cane host client.")
    parser.add_argument("--pi-host", required=True, help="Raspberry Pi hostname or address on the prototype network")
    SERVER_IP = parser.parse_args().pi_host
    SERVER_PORT = 8000
    MODEL_PATH = "best.pt"  # Path to the trained tactile-paving model.
    TARGET_CLASSES = ["pave"]
    CONF_THRES = 0.5
    IOU_THRES = 0.45
    DISPLAY_MODE = "both"

    print("AI Assist Cane: PC navigation client")

    # Create the voice command client and retry until it connects.
    commander = VoiceCommander(SERVER_IP)
    print("Connecting to the voice command service on port 8001.")
    print("The client will keep trying to connect. Press Ctrl+C to exit.")
    commander.connect(retry=True, retry_interval=3)  # Keep retrying.

    # Create the video client and retry until it connects.
    client = CameraClient(SERVER_IP, SERVER_PORT)
    print(f"Connecting to the video service at {SERVER_IP}:{SERVER_PORT}.")
    client.connect(retry=True, retry_interval=3)  # Keep retrying.

    # Load the detection models.
    try:
        detector = BlindPathSegmentationCamera(
            model_path=MODEL_PATH,
            target_classes=TARGET_CLASSES,
            conf_thres=CONF_THRES,
            iou_thres=IOU_THRES
        )
        print("Detection models loaded.")
    except Exception as e:
        print(f"Could not load the detection models: {e}")
        return

    # Start the main loop.
    if client.start_receive():
        try:
            print("Navigation is running.")
            display_blind_path_detection(client, detector, commander, DISPLAY_MODE)
        except KeyboardInterrupt:
            print("\nInterrupted by user.")
        finally:
            client.stop()
            commander.close()
            print("PC client exited.")


if __name__ == "__main__":
    main()