"""Compare the two position codecs and count SDK calls on a fake transport."""
import ast
import binascii
import hashlib
import json
import math
from pathlib import Path
import re
import subprocess
import tempfile
from types import SimpleNamespace


ROOT = Path(__file__).resolve().parents[2]
SDK = ROOT / 'src/Alicia-D-SDK-use/alicia_d_sdk/hardware/servo_driver.py'
ROS = ROOT / '.worktrees/protocol-v3-upgrade/src/real-arm/alicia_d_driver'
ROS_HEADER = ROS / 'include/alicia_d_driver/sdk_position_codec.hpp'
ROS_DRIVER = ROS / 'src/alicia_d_driver_node.cpp'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def sdk_methods(sent):
    names = {'set_joint_and_gripper', '_build_joint_frame', '_rad_to_hardware_value',
             '_value_to_hardware_value_speed', '_gripper_speed_deg_s_to_ticks'}
    tree = ast.parse(SDK.read_bytes(), filename=str(SDK))
    driver = next(row for row in tree.body if isinstance(row, ast.ClassDef) and row.name == 'ServoDriver')
    methods = [row for row in driver.body if isinstance(row, ast.FunctionDef) and row.name in names]
    assert {m.name for m in methods} == names
    for method in methods:
        method.returns = None
        for arg in method.args.args:
            arg.annotation = None
    quiet = lambda *args, **kwargs: None
    scope = dict(math=math, logger=SimpleNamespace(debug=quiet, error=quiet, warning=quiet),
                 np=SimpleNamespace(ndarray=type('UnusedArray', (), {})))
    exec(compile(ast.Module(body=methods, type_ignores=[]), str(SDK), 'exec'), scope)
    instance = SimpleNamespace(
        FRAME_HEADER=0xaa, FRAME_FOOTER=0xff, CMD_JOINT=6, DEFAULT_GRIPPER_SPEED_TICKS=5500,
        RAD_TO_DEG=180/math.pi, joint_count=6, debug_mode=False,
        data_parser=SimpleNamespace(get_joint_state=lambda: None),
        serial_comm=SimpleNamespace(
            send_data=lambda frame: sent.append(bytes(frame)) or True,
            calculate_checksum=lambda data: binascii.crc32(bytes(data)) & 255),
    )
    for name in names:
        setattr(instance, name, scope[name].__get__(instance))
    return instance


def check_ros_codec():
    match = re.search(r'static uint16_t speed_deg_s_to_hw\(double speed_deg_s\)\n\{.*?\n\}',
                      ROS_DRIVER.read_text(), re.S)
    assert match is not None
    with tempfile.TemporaryDirectory(prefix='j5-codec-offline-') as local:
        directory = Path(local)
        cpp = directory / 'verify.cc'
        cpp.write_text('#include <iostream>\n#include "alicia_d_driver/sdk_position_codec.hpp"\n'
                       + match.group(0) + '\n' + r'''
int main() {
    for (int word = 0; word < 4096; ++word) {
        const auto original = sdk_joint_position_decode(word);
        const auto interior = ((word + 0.25) / 4096.0 * 360.0 - 180.0) * M_PI / 180.0;
        if (sdk_joint_position_encode(original) != word ||
            sdk_joint_position_encode(interior) != word) return 1;
    }
    std::cout << speed_deg_s_to_hw(10.0);
}
''')
        binary = directory / 'verify'
        subprocess.run(['g++', '-std=c++14', '-I', str(ROS / 'include'), str(cpp), '-o', str(binary)],
                       check=True, timeout=20)
        return int(subprocess.check_output([str(binary)], timeout=4))


def signed_angle(word):
    return (word / 4096.0 * 360.0 - 180.0) * math.pi / 180.0


def verify():
    ros_speed_word = check_ros_codec()
    frames = []
    sdk = sdk_methods(frames)
    ordinary_mismatches = [word for word in range(4096)
                           if sdk._rad_to_hardware_value(signed_angle(word)) != word]
    assert ordinary_mismatches
    assert all(sdk._rad_to_hardware_value(signed_angle(word + .25)) == word for word in range(4096))
    target_words = [2011, 2030, 2061, 2047, 2039, 2070]
    assert sdk.set_joint_and_gripper(
        joint_angles=[signed_angle(word + .25) for word in target_words],
        gripper_value=731, speed_deg_s=10.0, gripper_speed_deg_s=None)
    assert len(frames) == 1
    frame = frames[0]
    assert len(frame) == 34 and tuple(frame[:4]) == (0xaa, 6, 3, 0x1c)
    assert frame[-1] == 255 and frame[-2] == binascii.crc32(frame[1:-2]) & 255
    words = [int.from_bytes(frame[index:index+2], 'little') for index in range(4, 32, 2)]
    assert words[0:12:2] == target_words and words[1:12:2] == [ros_speed_word] * 6
    assert words[12:] == [731, 5500]
    return dict(
        sdk_low_level_source_sha256=digest(SDK), ros_codec_sha256=digest(ROS_HEADER),
        ros_driver_source_sha256=digest(ROS_DRIVER),
        native_ros_round_trip_words_checked=4096,
        plain_vendor_round_trip_position_mismatches=len(ordinary_mismatches),
        word_preserving_representatives_checked=4096,
        requested_speed_deg_s=10.0, matched_speed_word=ros_speed_word,
        synthetic_joint_words=target_words, mock_position_write_count=len(frames),
        device_access=False, physical_hold_tested=False,
    )


if __name__ == '__main__':
    print(json.dumps(verify(), indent=2))
