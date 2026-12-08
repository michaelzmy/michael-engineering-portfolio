import cv2
import numpy as np
import time


def run_detection():
    # Initialize the camera.
    cap = cv2.VideoCapture(0)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    if not cap.isOpened():
        print("Could not open the camera.")
        return

    # Circle detection settings
    CLAHE_CLIP = 2.5
    MIN_RADIUS = 185
    MAX_RADIUS = 220
    PARAM_1 = 25  # Canny edge threshold for circle detection.
    # Raise this threshold for fewer false positives or lower it for fewer missed circles.
    PARAM_2 = 40

    # Create a CLAHE contrast enhancer.
    clahe = cv2.createCLAHE(clipLimit=CLAHE_CLIP, tileGridSize=(8, 8))

    # Track time to limit console output.
    last_print_time = 0

    print(f"Circle detection started. Radius range: {MIN_RADIUS} to {MAX_RADIUS}. Accumulator threshold: {PARAM_2}.")
    print("Press q to quit.")

    while True:
        ret, frame = cap.read()
        if not ret:
            break

        # Preprocess the image.
        # Convert the frame to grayscale.
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # Enhance local contrast with CLAHE.
        enhanced = clahe.apply(gray)

        # Apply Gaussian blur to reduce noise.
        blurred = cv2.GaussianBlur(enhanced, (11, 11), 0)

        # Detect circles with the Hough Circle Transform.
        circles = cv2.HoughCircles(
            blurred,
            cv2.HOUGH_GRADIENT,
            dp=1.2,
            minDist=100,  # Minimum separation between detected circle centers.
            param1=PARAM_1,
            param2=PARAM_2,
            minRadius=MIN_RADIUS,
            maxRadius=MAX_RADIUS
        )

        # Display detection results.
        if circles is not None:
            # Round the circle coordinates and radii to integers.
            circles = np.uint16(np.around(circles))

            # Use the first detected circle.
            target = circles[0, 0]
            x, y, r = target[0], target[1], target[2]

            # Draw the circle outline in green.
            cv2.circle(frame, (x, y), r, (0, 255, 0), 4)
            # Mark the center in red.
            cv2.circle(frame, (x, y), 2, (0, 0, 255), 3)

            # Label the detection in the frame.
            info_text = f"Detected: ({x},{y}) R={r}"
            cv2.putText(frame, info_text, (x - 60, y - 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

            # Print a result at most every half second.
            if time.time() - last_print_time > 0.5:
                print(f"Circle detected at ({x}, {y}) with radius {r}.")
                last_print_time = time.time()

        # Display the camera image.
        cv2.imshow('Final Detection', frame)
        # Uncomment the next line to preview the processed image.
        # cv2.imshow('Computer View', blurred)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    run_detection()