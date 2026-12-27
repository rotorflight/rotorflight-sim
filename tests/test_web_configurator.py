"""The Configurator's server (heli/web_configurator.py): what it keeps for a computer without
internet, and its serial port when the flight controller goes away."""
import base64
import hashlib
import os
import socket
import struct
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'heli'))
from web_configurator import WebConfigurator  # noqa: E402


class Kept(unittest.TestCase):
    """The web build's site: a dict; what is missing there can't be loaded."""

    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.store = d.name
        self.site = {}

    def app(self):
        """fly.py, started again."""
        app = WebConfigurator(self.store, 1, lambda: True, 0)
        self.addCleanup(app._server.server_close)

        def fetch(name):
            if name not in self.site:
                raise OSError(name)
            return self.site[name]
        app._fetch = fetch
        return app

    def test_offline(self):
        self.assertRaises(OSError, self.app().file, 'index.html')
        self.site = {'service-worker.js': b'1', 'index.html': b'<head>one', 'a.js': b'a'}
        app = self.app()
        self.assertIn(b'one', app.file('index.html'))
        self.assertEqual(app.file('a.js'), b'a')
        self.site = {}
        app = self.app()
        self.assertIn(b'one', app.file('index.html'))
        self.assertEqual(app.file('a.js'), b'a')

    def test_a_new_version_that_does_not_arrive(self):
        self.site = {'service-worker.js': b'1', 'index.html': b'<head>one'}
        self.app().file('index.html')
        self.site = {'service-worker.js': b'2'}                  # the connection breaks after it
        self.assertIn(b'one', self.app().file('index.html'))
        self.site = {}
        self.assertIn(b'one', self.app().file('index.html'))
        self.site = {'service-worker.js': b'2', 'index.html': b'<head>two'}
        self.assertIn(b'two', self.app().file('index.html'))


class Serial(unittest.TestCase):

    def closes(self, end):
        """The page's end of the serial port when the flight controller's is ended by end(uart)."""
        with socket.create_server(('127.0.0.1', 0)) as uart, tempfile.TemporaryDirectory() as store:
            app = WebConfigurator(store, uart.getsockname()[1], lambda: True, 0)
            app.start()
            self.addCleanup(app.stop)
            port = app._server.server_address[1]
            with socket.create_connection(('127.0.0.1', port), timeout=5) as page:
                key = base64.b64encode(hashlib.md5().digest()).decode()
                page.sendall(('GET /serial HTTP/1.1\r\nHost: 127.0.0.1:%d\r\nUpgrade: websocket\r\n'
                              'Sec-WebSocket-Key: %s\r\n\r\n' % (port, key)).encode())
                board, _ = uart.accept()
                got = b''
                while b'\r\n\r\n' not in got:
                    got += page.recv(4096)
                board.sendall(b'hi')
                while not got.endswith(b'\x82\x02hi'):
                    got += page.recv(4096)
                end(board)
                got = b''
                while len(got) < 2:
                    data = page.recv(4096)
                    if not data:
                        break
                    got += data
                return got

    def test_reboot(self):
        self.assertEqual(self.closes(lambda board: board.close()), b'\x88\x00')

    def test_reset(self):
        def reset(board):
            board.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack('hh' if os.name == 'nt' else 'ii', 1, 0))
            board.close()
        self.assertEqual(self.closes(reset), b'\x88\x00')


if __name__ == '__main__':
    unittest.main()
