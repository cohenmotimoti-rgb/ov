import sys, zmq, msgpack, numpy as np, cv2

fmt = sys.argv[1] if len(sys.argv) > 1 else "raw"   # raw or jpeg
w, h = 1280, 720                                     # must match --stream_res for raw

sock = zmq.Context().socket(zmq.SUB)
sock.bind("tcp://*:5561")
sock.setsockopt(zmq.SUBSCRIBE, b"camera/image")
while True:
    topic, payload = sock.recv_multipart()
    data = msgpack.unpackb(payload)
    if fmt == "jpeg":
        img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    else:
        img = np.frombuffer(data, np.uint8).reshape(h, w, 3)   # BGR
    cv2.imshow("drone", img)
    if cv2.waitKey(1) == 27:   # Esc quits
        break
