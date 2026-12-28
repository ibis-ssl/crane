"""MCAP読み込み共通ユーティリティ."""

import logging
from pathlib import Path

logger = logging.getLogger(__name__)


def resolve_mcap_path(path: Path) -> Path:
    """ディレクトリから.mcapファイルを解決する."""
    if path.is_dir():
        mcap_files = list(path.glob("*.mcap"))
        if not mcap_files:
            raise FileNotFoundError(f"No .mcap file found in {path}")
        if len(mcap_files) > 1:
            logger.warning(f"Multiple .mcap files found, using {mcap_files[0]}")
        return mcap_files[0]
    return path


def open_sequential_reader(mcap_path: Path):
    """bag を読む reader を返す. メッセージごとに圧縮した bag では展開して返す."""
    try:
        from rosbag2_py import (
            ConverterOptions,
            SequentialCompressionReader,
            SequentialReader,
            StorageOptions,
        )
    except ImportError as e:
        raise ImportError(
            "rosbag2_py が必要です。ROS 2 rosbag2パッケージをインストールしてください。"
        ) from e

    storage_options = StorageOptions(uri=str(mcap_path.parent), storage_id="mcap")
    converter_options = ConverterOptions(
        input_serialization_format="cdr", output_serialization_format="cdr"
    )
    reader = SequentialReader()
    reader.open(storage_options, converter_options)
    if reader.get_metadata().compression_mode:
        # SequentialCompressionReader は圧縮していない bag を開けないので、確かめてから替える
        reader = SequentialCompressionReader()
        reader.open(storage_options, converter_options)
    return reader
