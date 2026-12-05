"""A local multipart-JPEG stream like camrec's /live, for the GIL test. Usage: mjpeg_server.py PORT FPS KB"""
import socket, sys, time, os, threading
port, fps, kb = int(sys.argv[1]), float(sys.argv[2]), int(sys.argv[3])
body = os.urandom(kb * 1024)
srv = socket.socket(); srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1); srv.bind(("127.0.0.1", port)); srv.listen(4)
def serve(c):
    c.recv(4096)
    c.sendall(b"HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=f\r\n\r\n")
    k = 0; t0 = time.time()
    while True:
        k += 1
        h = b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\nX-Frame: %d\r\nX-Time: %.3f\r\n\r\n" % (len(body), k, time.time())
        try: c.sendall(h + body + b"\r\n")
        except OSError: return
        nxt = t0 + k / fps; d = nxt - time.time()
        if d > 0: time.sleep(d)
while True:
    c, _ = srv.accept(); threading.Thread(target=serve, args=(c,), daemon=True).start()
