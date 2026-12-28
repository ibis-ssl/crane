"""bag に埋め込まれた型定義によるメッセージの復号.

`deserialize_message` はインストール済みの型で読むので、記録した後にメッセージの項目が
変わると古い bag を正しく読めない。ここでは型のハッシュを比べ、違うトピックだけ、
bag に入っている定義（ros2msg 形式）から CDR を読む。
"""

import json
import logging
import re
import struct
from collections.abc import Callable
from pathlib import Path
from types import SimpleNamespace
from typing import Any

logger = logging.getLogger(__name__)

Decoder = Callable[[bytes], Any]

_PRIMITIVES = {
    "bool": "?",
    "byte": "B",
    "char": "B",
    "int8": "b",
    "uint8": "B",
    "int16": "h",
    "uint16": "H",
    "int32": "i",
    "uint32": "I",
    "int64": "q",
    "uint64": "Q",
    "float32": "f",
    "float64": "d",
}
_CDR_HEADER_SIZE = 4
_SEPARATOR = re.compile(r"^=+\s*$", re.MULTILINE)
_CONSTANT = re.compile(r"^\S+\s+[A-Z][A-Z0-9_]*\s*=")
_FIELD = re.compile(
    r"^(?P<base>[A-Za-z][\w/]*)(?:<=\d+)?"
    r"(?P<array>\[(?:<=)?\d*\])?\s+(?P<name>[a-z]\w*)(?:\s|$)"
)


class _Cursor:
    """CDR の読み取り位置. 整列はカプセル化ヘッダーの直後を基準にする."""

    def __init__(self, data: bytes):
        # 0x0000 / 0x0001 は通常の CDR。ほかの表現は整列の規則が違う
        if data[0] != 0 or data[1] > 1:
            raise ValueError(f"未対応の CDR 表現です: {data[:2].hex()}")
        self.data = data
        self.pos = _CDR_HEADER_SIZE
        self.endian = "<" if data[1] & 1 else ">"

    def read(self, code: str, count: int = 1) -> tuple:
        size = struct.calcsize("=" + code)
        self.pos += -(self.pos - _CDR_HEADER_SIZE) % size
        values = struct.unpack_from(f"{self.endian}{count}{code}", self.data, self.pos)
        self.pos += size * count
        return values

    def read_string(self) -> str:
        length = self.read("I")[0]
        if self.pos + length > len(self.data):
            raise ValueError("文字列がメッセージの末尾を越えています")
        raw = self.data[self.pos : self.pos + length]
        self.pos += length
        return raw.rstrip(b"\0").decode("utf-8", errors="replace")


Reader = Callable[[_Cursor], Any]


def _normalize(type_name: str) -> str:
    """`pkg/msg/Name` と `pkg/Name` を `pkg/Name` に揃える."""
    parts = type_name.split("/")
    return f"{parts[0]}/{parts[-1]}"


def _split_definitions(root_type: str, text: str) -> dict[str, str]:
    root, *rest = _SEPARATOR.split(text)
    definitions = {_normalize(root_type): root}
    for block in rest:
        header, _, body = block.lstrip("\n").partition("\n")
        if not header.startswith("MSG: "):
            raise ValueError(f"型定義の見出しを解釈できません: {header!r}")
        definitions[_normalize(header.removeprefix("MSG: ").strip())] = body
    return definitions


def _array_reader(element: Reader, code: str | None, array: str) -> Reader:
    fixed = int(array[1:-1]) if array[1:-1].isdigit() else None

    def read_array(cursor: _Cursor) -> list:
        count = cursor.read("I")[0] if fixed is None else fixed
        if count == 0:
            return []
        if code is not None:
            return list(cursor.read(code, count))
        return [element(cursor) for _ in range(count)]

    return read_array


class _SchemaCompiler:
    def __init__(self, definitions: dict[str, str]):
        self._definitions = definitions
        self._readers: dict[str, Reader] = {}

    def message_reader(self, type_name: str) -> Reader:
        if type_name not in self._readers:
            self._readers[type_name] = self._compile(type_name)
        return self._readers[type_name]

    def _compile(self, type_name: str) -> Reader:
        if type_name not in self._definitions:
            raise ValueError(f"bag に {type_name} の型定義がありません")
        package = type_name.split("/")[0]
        fields: list[tuple[str, Reader]] = []
        for raw_line in self._definitions[type_name].splitlines():
            line = raw_line.split("#", 1)[0].strip()
            if not line or _CONSTANT.match(line):
                continue
            match = _FIELD.match(line)
            if match is None:
                raise ValueError(f"{type_name} の定義を解釈できません: {raw_line!r}")
            reader = self._field_reader(package, match["base"], match["array"])
            fields.append((match["name"], reader))

        def read_message(cursor: _Cursor) -> SimpleNamespace:
            if not fields:
                cursor.read("B")  # 空のメッセージは 1 バイトの詰め物を持つ
            return SimpleNamespace(**{name: read(cursor) for name, read in fields})

        return read_message

    def _field_reader(self, package: str, base: str, array: str | None) -> Reader:
        code = _PRIMITIVES.get(base)
        element: Reader
        if code is not None:

            def element(cursor: _Cursor) -> Any:
                return cursor.read(code)[0]

        elif base == "string":
            element = _Cursor.read_string
        elif base == "wstring":
            raise ValueError("wstring には対応していません")
        else:
            name = _normalize(base) if "/" in base else f"{package}/{base}"
            element = self.message_reader(name)
        return element if array is None else _array_reader(element, code, array)


def compile_decoder(type_name: str, definition: str) -> Decoder:
    """型定義（ros2msg 形式。依存する型を含む）から復号関数を作る.

    戻り値は項目名でアクセスできるオブジェクトで、定数は含まない。
    """
    compiler = _SchemaCompiler(_split_definitions(type_name, definition))
    read = compiler.message_reader(_normalize(type_name))

    def decode(data: bytes) -> Any:
        return read(_Cursor(data))

    return decode


def installed_type_hash(type_name: str) -> str | None:
    """インストール済みの型のハッシュ（RIHS01_...）. 型が無ければ None."""
    from ament_index_python.packages import (
        PackageNotFoundError,
        get_package_share_directory,
    )

    package, _, name = type_name.split("/")
    try:
        share = Path(get_package_share_directory(package))
        description = json.loads((share / "msg" / f"{name}.json").read_text())
    except (PackageNotFoundError, FileNotFoundError):
        return None
    for entry in description["type_hashes"]:
        if entry["type_name"] == type_name:
            return entry["hash_string"]
    return None


def make_decoders(reader: Any, topics: set[str] | None = None) -> dict[str, Decoder]:
    """トピックごとの復号関数を返す. topics を省くと bag の全トピックが対象.

    記録時と型が同じなら通常の `deserialize_message`、違えば埋め込みの定義で読む。
    ハッシュが無い bag は型が同じか分からないので、定義があれば定義で読む。
    """
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    def installed_decoder(type_name: str) -> Decoder:
        message_class = get_message(type_name)
        return lambda data: deserialize_message(data, message_class)

    definitions: dict[str, list[Any]] | None = None
    decoders: dict[str, Decoder] = {}
    for topic in reader.get_all_topics_and_types():
        if topics is not None and topic.name not in topics:
            continue
        recorded = topic.type_description_hash
        if recorded and recorded == installed_type_hash(topic.type):
            decoders[topic.name] = installed_decoder(topic.type)
            continue
        if definitions is None:
            definitions = {}
            for entry in reader.get_all_message_definitions():
                definitions.setdefault(entry.topic_type, []).append(entry)
        candidates = definitions.get(topic.type, [])
        if not recorded and not any(
            d.encoding == "ros2msg" and d.encoded_message_definition for d in candidates
        ):
            decoders[topic.name] = installed_decoder(topic.type)
            continue
        if len({d.encoded_message_definition for d in candidates}) > 1:
            # rosbag2 の API では、どのトピックがどの定義で書かれたかを特定できない
            raise ValueError(
                f"{topic.type} の異なる型定義が bag に複数あり、"
                f"{topic.name} をどれで読むか決められません"
            )
        definition = candidates[0] if candidates else None
        if definition is None or definition.encoding != "ros2msg":
            raise ValueError(
                f"{topic.name} ({topic.type}) は記録時と型が違い、"
                "bag に読める型定義もありません"
            )
        logger.info("%s は記録時の型定義で読みます", topic.name)
        decoders[topic.name] = compile_decoder(
            topic.type, definition.encoded_message_definition
        )
    return decoders
