"""Assert isolation without opening a device or connecting to any address."""
import ctypes
import errno
import json
import os
from pathlib import Path


def main():
    output = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    libc = ctypes.CDLL('libc.so.6', use_errno=True)
    libc.socket.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_int]
    descriptor = libc.socket(2, 1, 0)  # AF_INET, SOCK_STREAM, no destination.
    assert descriptor == -1 and ctypes.get_errno() == errno.EPERM
    assert os.readlink('/proc/self/ns/net') != os.environ['INTEGRATED_HOST_NET_NS']
    assert not list(Path('/dev').glob('ttyUSB*'))
    assert not list(Path('/dev').glob('ttyACM*'))
    assert not list(Path('/dev').glob('video*'))
    assert not Path('/dev/bus/usb').exists()
    assert not Path('/dev/dri').exists()
    assert list(Path('/sys').iterdir()) == []
    assert list(Path('/run').iterdir()) == []
    mounts = [line.split() for line in Path('/proc/self/mountinfo').read_text().splitlines()]
    root = [row for row in mounts if row[4] == '/'][-1]
    assert 'ro' in root[5].split(',')
    result = dict(passed=True, native_socket_creation_denied=True,
        network_connection_attempted=False, hardware_open_attempted=False,
        private_network=True, physical_devices_hidden=True, root_read_only=True)
    (output / 'probe.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result))


if __name__ == '__main__':
    main()

