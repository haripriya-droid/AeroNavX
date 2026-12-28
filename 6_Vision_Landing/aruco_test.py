import cv2
import numpy as np

d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
if hasattr(cv2.aruco, 'generateImageMarker'):
    m = cv2.aruco.generateImageMarker(d, 7, 200)
else:
    m = cv2.aruco.drawMarker(d, 7, 200)
cv2.imwrite('marker.png', m)

small = cv2.resize(m, (100, 100), interpolation=cv2.INTER_NEAREST)
small = cv2.copyMakeBorder(small, 10, 10, 10, 10, cv2.BORDER_CONSTANT, value=255)
view = np.full((480, 640), 180, np.uint8)
view[100:220, 400:520] = small

if hasattr(cv2.aruco, 'ArucoDetector'):
    det = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters())
    corners, ids, _ = det.detectMarkers(view)
else:
    corners, ids, _ = cv2.aruco.detectMarkers(view, d, parameters=cv2.aruco.DetectorParameters_create())

if ids is None:
    print("No marker found")
else:
    c = corners[0][0]
    cx, cy = c[:, 0].mean(), c[:, 1].mean()
    print("Detected ID", int(ids.flatten()[0]), "at pixel", round(cx), round(cy))
    out = cv2.cvtColor(view, cv2.COLOR_GRAY2BGR)
    cv2.aruco.drawDetectedMarkers(out, corners, ids)
    cv2.imwrite('test_view.png', out)
    print("Saved marker.png and test_view.png")
