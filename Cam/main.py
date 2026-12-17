import cv2
import numpy as np

cam = cv2.VideoCapture(0)

# Check if camera opened successfully
if not cam.isOpened():
    print("Error: Could not open camera")
    exit()

while True:
    # Capture frame-by-frame
    ret, frame = cam.read()
    
    if not ret:
        print("Error: Failed to capture frame")
        break
    
    
    kernel = np.array([[0, -1, 0],[-1,5,-1],[0,-1,0]]) # choose your kernel
    new_frame = cv2.filter2D(frame, -1, kernel)

    cv2.imshow("unfiltered", frame)
    cv2.imshow("filtered", new_frame)

    # Press 'q' to quit and save
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break


# Release everything when done
cam.release()
cv2.destroyAllWindows()
cv2.waitKey(1)
