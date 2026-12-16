"""A new client's first request must survive a server that discovers its writer late."""
import os
import subprocess

import pytest


@pytest.mark.parametrize('mode', ['late-discovery', 'short-timeout'])
def test_first_request(mode):
    result = subprocess.run([os.environ['UNITREE_API_FIRST_REQUEST_TEST'], mode],
                            capture_output=True, text=True, timeout=25)
    assert result.returncode == 0, result.stdout + result.stderr
