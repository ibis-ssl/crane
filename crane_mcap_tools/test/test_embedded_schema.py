# Copyright (c) 2026 ibis-ssl
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""埋め込みの型定義による復号が、記録時の型での復号と一致することを固定する."""

import struct
from types import SimpleNamespace

import numpy as np
import pytest
import rosbag2_py
from crane_mcap_tools.embedded_schema import compile_decoder, make_decoders
from rclpy.serialization import serialize_message

from crane_mcap_tools import embedded_schema
from crane_msgs.msg import (
    NamedString,
    PositionTargetMode,
    RobotCommand,
    RobotCommands,
    RobotInfo,
    WorldModel,
)


def world_model():
    msg = WorldModel()
    msg.header.stamp.sec = 1_766_000_000
    msg.header.frame_id = "field"
    msg.is_yellow = True
    msg.field_info.x = 12.0
    msg.robot_info_ours = [
        RobotInfo(id=i, velocity_norm=0.5 * i, motor_temperatures=list(range(i)))
        for i in range(4)
    ]
    msg.robot_info_ours[3].pose.x = -1.25
    return msg


def robot_commands():
    target = PositionTargetMode(target_x=1.5, path_valid=True)
    target.path_vertex_x = [0.5, 1.0, 1.5]
    command = RobotCommand(robot_id=8, latency_ms=100.0, position_target_mode=[target])
    command.planning_factors = [NamedString(name="経路", value="a")]
    return RobotCommands(robot_commands=[command, RobotCommand(robot_id=3)])


def assert_same(decoded, original):
    """original（ROS のメッセージ）の全項目が decoded と同じ値か."""
    if hasattr(original, "get_fields_and_field_types"):
        names = original.get_fields_and_field_types()
        assert set(vars(decoded)) == set(names)
        for name in names:
            assert_same(getattr(decoded, name), getattr(original, name))
    elif isinstance(original, str | bytes | bool | int | float):
        assert decoded == original
    else:
        assert len(decoded) == len(original)
        for a, b in zip(decoded, original, strict=True):
            assert_same(a, b.item() if isinstance(b, np.generic) else b)


@pytest.fixture
def reader(tmp_path):
    uri = str(tmp_path / "bag")
    storage = rosbag2_py.StorageOptions(uri=uri, storage_id="mcap")
    writer = rosbag2_py.SequentialWriter()
    writer.open(storage, rosbag2_py.ConverterOptions("cdr", "cdr"))
    messages = {"/world_model": world_model(), "/robot_commands": robot_commands()}
    for i, (topic, msg) in enumerate(messages.items()):
        type_name = f"crane_msgs/msg/{type(msg).__name__}"
        writer.create_topic(
            rosbag2_py.TopicMetadata(
                id=i,
                name=topic,
                type=type_name,
                serialization_format="cdr",
                type_description_hash=embedded_schema.installed_type_hash(type_name),
            )
        )
        writer.write(topic, serialize_message(msg), i)
    writer.close()
    opened = rosbag2_py.SequentialReader()
    opened.open(storage, rosbag2_py.ConverterOptions("cdr", "cdr"))
    return opened


def read_all(reader, decoders):
    result = {}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        result[topic] = decoders[topic](data)
    return result


def test_same_type_uses_installed_class(reader):
    messages = read_all(reader, make_decoders(reader))

    assert messages["/world_model"] == world_model()
    assert messages["/robot_commands"] == robot_commands()


def test_changed_type_is_read_with_embedded_definition(reader, monkeypatch):
    monkeypatch.setattr(embedded_schema, "installed_type_hash", lambda _: "RIHS01_new")

    messages = read_all(reader, make_decoders(reader))

    assert isinstance(messages["/world_model"], SimpleNamespace)
    assert_same(messages["/world_model"], world_model())
    assert_same(messages["/robot_commands"], robot_commands())


def fake_reader(definitions, type_description_hash):
    topic = SimpleNamespace(
        name="/t",
        type="crane_msgs/msg/WorldModel",
        type_description_hash=type_description_hash,
    )
    return SimpleNamespace(
        get_all_topics_and_types=lambda: [topic],
        get_all_message_definitions=lambda: definitions,
    )


def test_bag_without_hash_prefers_embedded_definition():
    definition = SimpleNamespace(
        topic_type="crane_msgs/msg/WorldModel",
        encoding="ros2msg",
        encoded_message_definition="uint32 old",
    )
    old = b"\x00\x01\x00\x00" + struct.pack("<I", 7)

    assert make_decoders(fake_reader([definition], ""))["/t"](old).old == 7
    # 定義も無ければ、インストール済みの型で読むしかない
    decoder = make_decoders(fake_reader([], ""))["/t"]
    assert decoder(serialize_message(world_model())) == world_model()


def test_unsupported_cdr_representation_is_an_error():
    with pytest.raises(ValueError, match="CDR 表現"):
        compile_decoder("pkg/msg/Root", "uint32 a")(b"\x00\x07\x00\x00" + bytes(4))


def test_only_requested_topics_are_returned(reader):
    assert set(make_decoders(reader, {"/world_model", "/missing"})) == {"/world_model"}


def test_missing_definition_is_an_error(monkeypatch):
    topic = SimpleNamespace(
        name="/t", type="crane_msgs/msg/WorldModel", type_description_hash="RIHS01_old"
    )
    fake = SimpleNamespace(
        get_all_topics_and_types=lambda: [topic], get_all_message_definitions=list
    )

    with pytest.raises(ValueError, match="記録時と型が違い"):
        make_decoders(fake)


def test_conflicting_definitions_of_same_type_are_an_error():
    topic = SimpleNamespace(
        name="/t", type="pkg/msg/Root", type_description_hash="RIHS01_old"
    )
    definitions = [
        SimpleNamespace(
            topic_type="pkg/msg/Root",
            encoding="ros2msg",
            encoded_message_definition=text,
        )
        for text in ("uint32 old", "uint32 new")
    ]
    fake = SimpleNamespace(
        get_all_topics_and_types=lambda: [topic],
        get_all_message_definitions=lambda: definitions,
    )

    with pytest.raises(ValueError, match="決められません"):
        make_decoders(fake)


def test_definition_syntax_and_alignment():
    definition = """\
uint8 MODE_A = 1
string LABEL="a # b"
bool flag false   # 既定値つき
float64 value
uint8[3] fixed
Child[<=2] children
string<=10 name "x"
================================================================================
MSG: pkg/Child
int16 v
Empty e
================================================================================
MSG: pkg/Empty
"""
    body = b"\x01" + b"\0" * 7 + struct.pack("<d", 2.5) + b"\x07\x08\x09" + b"\0"
    body += struct.pack("<I", 2) + struct.pack("<hB", -1, 0) + b"\0"
    body += struct.pack("<hB", 5, 0) + b"\0" + struct.pack("<I", 3) + b"ok\0"

    msg = compile_decoder("pkg/msg/Root", definition)(b"\0\x01\0\0" + body)

    assert (msg.flag, msg.value, msg.fixed, msg.name) == (True, 2.5, [7, 8, 9], "ok")
    assert [c.v for c in msg.children] == [-1, 5]


def test_unknown_syntax_is_an_error():
    with pytest.raises(ValueError, match="解釈できません"):
        compile_decoder("pkg/msg/Root", "int32 Bad-Name\n")
