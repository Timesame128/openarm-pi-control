"""Only the new transport's expiry and byte transparency; no SSH login or CAN."""
import os
import socket
import threading
import time
import unittest

from model_stdio_bridge import relay,validate_lease


class DirectTransportTests(unittest.TestCase):
    def test_expired_or_excessive_authorization_fails_closed(self):
        for deadline in (99.,100.,100.+9*3600,float('nan')):
            with self.assertRaises(ValueError):validate_lease(deadline,100.)
        self.assertEqual(validate_lease(200.,100.),100.)

    def test_relay_preserves_binary_bytes_both_directions(self):
        inbound_read,inbound_write=os.pipe();outbound_read,outbound_write=os.pipe()
        bridge,model=socket.socketpair();bridge.settimeout(2);model.settimeout(2)
        thread=threading.Thread(target=relay,args=(inbound_read,outbound_write,bridge,time.time()+3))
        thread.start()
        try:
            payload=bytes(range(256))*2;os.write(inbound_write,payload)
            self.assertEqual(model.recv(len(payload)),payload)
            reply=payload[::-1];model.sendall(reply)
            self.assertEqual(os.read(outbound_read,len(reply)),reply)
        finally:
            os.close(inbound_write);thread.join(timeout=3)
            for fd in (inbound_read,outbound_read,outbound_write):os.close(fd)
            bridge.close();model.close()
        self.assertFalse(thread.is_alive())


if __name__=='__main__':unittest.main(verbosity=2)
