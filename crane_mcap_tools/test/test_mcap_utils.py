# Copyright (c) 2026 ibis-ssl
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""圧縮の有無によらず、reader が展開済みのメッセージを返すことを固定する."""

from pathlib import Path

import pytest
import rosbag2_py
from crane_mcap_tools.mcap_utils import open_sequential_reader
from rclpy.serialization import deserialize_message, serialize_message
from std_msgs.msg import String


def write_bag(path: Path, compressed: bool) -> None:
    storage = rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap")
    converter = rosbag2_py.ConverterOptions("cdr", "cdr")
    if compressed:
        # crane.launch.xml の記録と同じ方式
        writer = rosbag2_py.SequentialCompressionWriter(
            rosbag2_py.CompressionOptions(
                compression_format="zstd",
                compression_mode=rosbag2_py.CompressionMode.MESSAGE,
                compression_queue_size=0,
                compression_threads=1,
            )
        )
    else:
        writer = rosbag2_py.SequentialWriter()
    writer.open(storage, converter)
    writer.create_topic(
        rosbag2_py.TopicMetadata(
            id=0, name="/text", type="std_msgs/msg/String", serialization_format="cdr"
        )
    )
    writer.write("/text", serialize_message(String(data="攻撃" * 50)), 1)
    # 圧縮用の writer には close() が無い。関数を抜けて破棄されるときに書き終わる


@pytest.mark.parametrize("compressed", [False, True])
def test_reads_messages_as_cdr(tmp_path: Path, compressed: bool):
    bag = tmp_path / "bag"
    write_bag(bag, compressed)

    reader = open_sequential_reader(next(bag.glob("*.mcap")))
    topic, data, _ = reader.read_next()

    assert topic == "/text"
    assert deserialize_message(data, String).data == "攻撃" * 50
