# Copyright (c) 2026 ibis-ssl
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Mainの機種別同期、未取得の軸、電流配置とCRCを検証する。"""

import json
import struct

from crane_packet_forge.feedback import crc8, decode_feedback


def test_feedback_machine_type_and_missing_values():
    data = bytearray(128)
    data[:2] = bytes.fromhex("AB EB")
    data[56:60] = bytes((10, 20, 30, 40))
    struct.pack_into("<f", data, 13, float("nan"))
    data[2] = crc8(data[3:])
    atlas = decode_feedback(bytes(data))
    assert atlas.machine_type == "4ws" and atlas.sync_valid
    assert atlas.motor_current == (1, 2, 3, 4)
    assert atlas.to_json()["yaw_angle"] is None
    json.dumps(atlas.to_json(), allow_nan=False)
    data[1] = 0xEA
    orion = decode_feedback(bytes(data))
    assert orion.machine_type == "orion" and orion.sync_valid
    data[1] = 0xEC
    assert not decode_feedback(bytes(data)).sync_valid
    data[1] = 0xEB
    data[3] ^= 1
    assert not decode_feedback(bytes(data)).sync_valid
