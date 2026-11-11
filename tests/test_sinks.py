"""Sinks (D4): scalar logger writers and the segmented table store."""

import csv
import io
import json
from pathlib import Path

import pytest

from loom.experiments.sinks import (
    CSVOutputFormat,
    CSVTableStore,
    HumanOutputFormat,
    JSONOutputFormat,
    Logger,
    configure,
)


def test_writers_receive_the_same_values(tmp_path: Path) -> None:
    stream = io.StringIO()
    logger = Logger(
        [
            HumanOutputFormat(stream),
            CSVOutputFormat(tmp_path / "progress.csv"),
            JSONOutputFormat(tmp_path / "progress.jsonl"),
        ]
    )
    for step in range(3):
        logger.record_many({"time_s": step * 1.5, "occupancy": 10.0 + step})
        logger.dump(step)
    with (tmp_path / "progress.csv").open(newline="") as handle:
        rows = list(csv.DictReader(handle))
    lines = [
        json.loads(x) for x in (tmp_path / "progress.jsonl").read_text().splitlines()
    ]
    assert [float(r["occupancy"]) for r in rows] == [10.0, 11.0, 12.0]
    assert [x["occupancy"] for x in lines] == [10.0, 11.0, 12.0]
    assert stream.getvalue().count("\n") == 3
    assert "occupancy=12" in stream.getvalue()


def test_csv_keys_are_fixed(tmp_path: Path) -> None:
    writer = CSVOutputFormat(tmp_path / "p.csv")
    writer.write({"a": 1.0}, 0)
    with pytest.raises(ValueError, match="keys changed"):
        writer.write({"b": 1.0}, 1)


def test_logger_truncation_after_a_step(tmp_path: Path) -> None:
    logger = configure(tmp_path, ["csv", "json"])
    for step in range(5):
        logger.record("x", float(step))
        logger.dump(step)
    logger.truncate_after(2)
    with (tmp_path / "progress.csv").open(newline="") as handle:
        assert [r["step"] for r in csv.DictReader(handle)] == ["0", "1", "2"]
    steps = [
        json.loads(x)["step"]
        for x in (tmp_path / "progress.jsonl").read_text().splitlines()
    ]
    assert steps == [0, 1, 2]
    reopened = configure(tmp_path, ["csv"])  # keeps the header of the existing file
    reopened.record("x", 3.0)
    reopened.dump(3)


def test_unknown_format_rejected(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="unknown"):
        configure(tmp_path, ["xml"])


def test_table_segments_round_trip(tmp_path: Path) -> None:
    store = CSVTableStore(tmp_path)
    store.append("aircraft", [{"id": "a", "latency": 1.5}, {"id": "b", "latency": 2.5}])
    store.close_segment(1)
    store.append("aircraft", [{"id": "c", "latency": 3.5}])
    store.append("events", [])
    store.close_segment(2)
    assert [p.name for p in store.segments("aircraft")] == [
        "part-00001.csv",
        "part-00002.csv",
    ]
    rows = store.read("aircraft")
    assert [r["id"] for r in rows] == ["a", "b", "c"]
    assert [float(r["latency"]) for r in rows] == [1.5, 2.5, 3.5]


def test_open_segment_is_lost_and_later_segments_deleted(tmp_path: Path) -> None:
    store = CSVTableStore(tmp_path)
    for index in (1, 2, 3):
        store.append("t", [{"k": index}])
        store.close_segment(index)
    store.append("t", [{"k": 99}])  # never closed
    store.delete_segments_after(2)
    assert [r["k"] for r in store.read("t")] == ["1", "2"]
    assert store.buffers["t"] == []


def test_columns_are_fixed_per_table(tmp_path: Path) -> None:
    store = CSVTableStore(tmp_path)
    store.append("t", [{"a": 1}])
    with pytest.raises(ValueError, match="columns"):
        store.append("t", [{"b": 1}])


def test_tensorboard_writer_without_the_extra_explains(tmp_path: Path) -> None:
    try:
        import tensorboardX  # type: ignore[import-not-found]  # noqa: F401
    except ImportError:
        with pytest.raises(ImportError, match="extra"):
            configure(tmp_path, ["tensorboard"])
    else:
        logger = configure(tmp_path, ["tensorboard"])
        logger.record("x", 1.0)
        logger.dump(0)
        logger.close()
        assert any((tmp_path / "tb").iterdir())
