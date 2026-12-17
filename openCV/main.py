import cv2
import numpy as np

image = cv2.imread('test.jpg') # give it a path of your image
cv2.imshow("image", image)
cv2.waitKey(1)