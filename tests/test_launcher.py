"""Regression coverage for opening the browser only after a healthy response."""

import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import patch

from anti_drone.web.server import create_server
from run_gui import announce_ready


class TestLauncher(unittest.TestCase):
    def test_readiness_opens_the_actual_available_port(self):
        with tempfile.TemporaryDirectory() as directory:
            server, controller = create_server(port=0, results_dir=Path(directory))
            serving = threading.Thread(target=server.serve_forever, daemon=True)
            serving.start()
            url = f"http://127.0.0.1:{server.server_address[1]}"
            try:
                with patch('run_gui.webbrowser.open', return_value=True) as browser:
                    announce_ready(url, True, threading.Event())
                    browser.assert_called_once_with(url)
            finally:
                server.shutdown()
                controller.shutdown()
                server.server_close()
                serving.join(timeout=2)

    def test_failed_readiness_does_not_open_the_browser(self):
        with patch('run_gui.build_opener') as opener, \
                patch('run_gui.time.monotonic', side_effect=[0, 11]), \
                patch('run_gui.webbrowser.open') as browser:
            opener.return_value.open.side_effect = OSError('Connection refused')
            announce_ready('http://127.0.0.1:1', True, threading.Event())
            browser.assert_not_called()


if __name__ == '__main__':
    unittest.main()
