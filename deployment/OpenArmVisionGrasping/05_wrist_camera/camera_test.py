import cv2

cap = cv2.VideoCapture(0, cv2.CAP_V4L2)

print("camera open:", cap.isOpened())

while True:
    ret, frame = cap.read()

    if ret:
        cv2.imshow("Arducam", frame)

    if cv2.waitKey(1) == 27:
        break

cap.release()
cv2.destroyAllWindows()
