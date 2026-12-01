"""unity_vesc.frame_link: length-prefixed JSON over a Unix socket (no ROS)."""
import json
import socket
import struct

import pytest

from clean_sim.unity_vesc.frame_link import FrameLink


def frame(obj):
    payload = json.dumps(obj).encode()
    return struct.pack('!I', len(payload)) + payload


def test_frames_both_ways_and_partial_reads(tmp_path):
    link = FrameLink(str(tmp_path / 'vesc.sock'))
    assert link.poll() == [] and not link.connected
    peer = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    peer.connect(link.path)
    data = frame({'type': 'vesc', 'vehicle_id': 1, 'linear_velocity': '0.5 0 0'}) + frame({'n': 2})
    peer.sendall(data[:7])                      # half a frame
    assert link.poll() == [] and link.connected
    peer.sendall(data[7:])
    assert link.poll() == [{'type': 'vesc', 'vehicle_id': 1, 'linear_velocity': '0.5 0 0'}, {'n': 2}]
    assert link.send({'type': 'command', 'throttle': 0.5})
    size = struct.unpack('!I', peer.recv(4))[0]
    assert json.loads(peer.recv(size)) == {'type': 'command', 'throttle': 0.5}
    peer.close()
    assert link.poll() == [] and not link.connected
    assert not link.send({'x': 1})
    link.close()


def test_second_server_on_a_live_socket_is_refused(tmp_path):
    link = FrameLink(str(tmp_path / 'vesc.sock'))
    with pytest.raises(RuntimeError):
        FrameLink(link.path)
    link.close()
    FrameLink(link.path).close()                # a stale socket file is replaced
