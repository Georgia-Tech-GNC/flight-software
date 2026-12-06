#!/usr/bin/env python3
"""Parse and interactively visualize the binary flight log.

The packet layouts mirror ``core/src/master_task.c`` exactly.  The firmware
copies native values from a little-endian Cortex-M target into the stream, so
all multi-byte values are decoded explicitly as little endian here.

Examples:

    python visualize_flight_logs.py flight_log.bin
    python visualize_flight_logs.py flight_log.bin --save flight_log.png
    python visualize_flight_logs.py flight_log.bin --save flight_log.pdf --no-show

Matplotlib's toolbar provides pan, box zoom, and image export.  This script
also provides a synchronized time-range slider, cursor-centered wheel zoom,
hover readouts, and click-to-hide legend entries.
"""

from __future__ import annotations

import argparse
from bisect import bisect_left, bisect_right
from collections.abc import Callable, Iterable, Sequence
from dataclasses import dataclass, field
from enum import IntEnum
import math
from pathlib import Path
import statistics
import struct
import sys
from typing import Any


MICROSECONDS_PER_SECOND = 1_000_000.0


class LogType(IntEnum):
    """Values from ``log_type_t`` in ``core/src/master_task.c``."""

    FSM_LOG_DATA = 1
    ADIS_LOG_DATA = 2
    LPS25HBTR_ALTITUDE_DATA = 3
    LSM6DSV_LOG_DATA = 4


class FsmState(IntEnum):
    """Values from ``fsm_state_t`` in ``core/src/master_task.c``."""

    GROUND = 0
    ARMED = 1
    ASCENT = 2
    PYRO = 3
    LANDED = 4
    EMERGENCY_STOP = 5


FSM_PACKET = struct.Struct("<BBBffQ")
ADIS_PACKET = struct.Struct("<B6fHQ")
ALTITUDE_PACKET = struct.Struct("<BfQ")
LSM6DSV_PACKET = struct.Struct("<B7f")

PACKET_STRUCTS: dict[LogType, struct.Struct] = {
    LogType.FSM_LOG_DATA: FSM_PACKET,
    LogType.ADIS_LOG_DATA: ADIS_PACKET,
    LogType.LPS25HBTR_ALTITUDE_DATA: ALTITUDE_PACKET,
    LogType.LSM6DSV_LOG_DATA: LSM6DSV_PACKET,
}

PACKET_DISPLAY_NAMES: dict[LogType, str] = {
    LogType.FSM_LOG_DATA: "FSM",
    LogType.ADIS_LOG_DATA: "ADIS16500",
    LogType.LPS25HBTR_ALTITUDE_DATA: "LPS25HBTR",
    LogType.LSM6DSV_LOG_DATA: "LSM6DSV",
}


class LogParseError(ValueError):
    """The byte stream does not contain a complete, recognized packet."""


@dataclass(frozen=True, slots=True)
class PacketRecord:
    packet_index: int
    byte_offset: int
    log_type: LogType


@dataclass(frozen=True, slots=True)
class FsmSample:
    packet_index: int
    timestamp_us: int
    state: int
    pyro_mask: int
    yaw_command: float
    pitch_command: float

    @property
    def pyro_1(self) -> int:
        return self.pyro_mask & 0x01

    @property
    def pyro_2(self) -> int:
        return (self.pyro_mask >> 1) & 0x01


@dataclass(frozen=True, slots=True)
class AdisSample:
    packet_index: int
    timestamp_us: int
    accel_x_mps2: float
    accel_y_mps2: float
    accel_z_mps2: float
    gyro_x_dps: float
    gyro_y_dps: float
    gyro_z_dps: float
    imu_status: int


@dataclass(frozen=True, slots=True)
class AltitudeSample:
    packet_index: int
    timestamp_us: int
    altitude_m: float


@dataclass(frozen=True, slots=True)
class Lsm6dsvSample:
    packet_index: int
    sensor_timestamp_s: float
    gyro_x_rads: float
    gyro_y_rads: float
    gyro_z_rads: float
    accel_x_mps2: float
    accel_y_mps2: float
    accel_z_mps2: float


@dataclass(slots=True)
class FlightLog:
    path: Path
    byte_count: int
    records: list[PacketRecord] = field(default_factory=list)
    fsm: list[FsmSample] = field(default_factory=list)
    adis: list[AdisSample] = field(default_factory=list)
    altitude: list[AltitudeSample] = field(default_factory=list)
    lsm6dsv: list[Lsm6dsvSample] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)

    @property
    def packet_count(self) -> int:
        return len(self.records)

    def count(self, log_type: LogType) -> int:
        return sum(record.log_type == log_type for record in self.records)


@dataclass(frozen=True, slots=True)
class ClockAlignment:
    """Session-aware mapping of sensor timestamps onto one continuous timeline."""

    offset_s: float
    candidate_count: int
    median_absolute_deviation_s: float | None
    packet_times_s: dict[int, float]
    segment_start_packet_indices: tuple[int, ...]
    segment_start_times_s: tuple[float, ...]


@dataclass(frozen=True, slots=True)
class TimeReference:
    origin_s: float
    axis_label: str
    description: str


def _truncated_packet_message(
    *, offset: int, log_type: LogType, expected: int, actual: int
) -> str:
    return (
        f"truncated {PACKET_DISPLAY_NAMES[log_type]} packet at byte offset "
        f"0x{offset:X}: expected {expected} bytes, found {actual}"
    )


def _packet_values_are_plausible(
    log_type: LogType, values: tuple[Any, ...]
) -> bool:
    """Reject false tag matches while searching for a new packet boundary."""

    if log_type == LogType.FSM_LOG_DATA:
        _, state, pyro_mask, yaw_command, pitch_command, _timestamp_us = values
        return (
            0 <= state <= int(FsmState.EMERGENCY_STOP)
            and 0 <= pyro_mask <= 0x03
            and math.isfinite(yaw_command)
            and math.isfinite(pitch_command)
            and abs(yaw_command) <= 1.0e9
            and abs(pitch_command) <= 1.0e9
        )

    float_values = values[1:7] if log_type != LogType.LPS25HBTR_ALTITUDE_DATA else values[1:2]
    if not all(math.isfinite(float(value)) and abs(float(value)) <= 1.0e9 for value in float_values):
        return False
    if log_type == LogType.LSM6DSV_LOG_DATA:
        sensor_timestamp_s = float(values[-1])
        return math.isfinite(sensor_timestamp_s) and 0.0 <= sensor_timestamp_s <= 1.0e9
    return True


def _plausible_packet_run(
    data: bytes, start: int, *, maximum_packets: int = 8
) -> tuple[int, int]:
    position = start
    packet_count = 0
    while position < len(data) and packet_count < maximum_packets:
        try:
            log_type = LogType(data[position])
        except ValueError:
            break
        packet_struct = PACKET_STRUCTS[log_type]
        packet_end = position + packet_struct.size
        if packet_end > len(data):
            break
        values = packet_struct.unpack_from(data, position)
        if not _packet_values_are_plausible(log_type, values):
            break
        packet_count += 1
        position = packet_end
    return packet_count, position


def _find_recovery_offset(data: bytes, start: int) -> int | None:
    """Find a strongly supported packet boundary after a damaged region."""

    for candidate in range(start, len(data)):
        if data[candidate] not in PACKET_STRUCTS:
            continue
        packet_count, run_end = _plausible_packet_run(data, candidate)
        if packet_count >= 8 or (run_end == len(data) and packet_count >= 2):
            return candidate
    return None


def parse_flight_log(path: Path, *, salvage_truncated_tail: bool = False) -> FlightLog:
    """Parse every packet from *path* without making alignment assumptions."""

    data = path.read_bytes()
    byte_count = len(data)
    result = FlightLog(path=path, byte_count=byte_count)
    offset = 0
    packet_index = 0
    while offset < byte_count:
        tag_value = data[offset]
        try:
            log_type = LogType(tag_value)
        except ValueError as error:
            remaining_bytes = byte_count - offset
            message = (
                f"unknown log tag 0x{tag_value:02X} at byte offset "
                f"0x{offset:X} ({remaining_bytes:,} bytes remain)"
            )
            if salvage_truncated_tail:
                recovery_offset = _find_recovery_offset(data, offset + 1)
                if recovery_offset is not None:
                    skipped = recovery_offset - offset
                    result.warnings.append(
                        message
                        + f"; skipped {skipped:,} damaged byte(s) and resumed at "
                        f"0x{recovery_offset:X}"
                    )
                    offset = recovery_offset
                    continue
                result.warnings.append(
                    message
                    + f"; ignored the {remaining_bytes:,}-byte unparseable tail"
                )
                break
            raise LogParseError(
                message
                + "; use --salvage-truncated-tail to search for the next "
                "well-supported packet boundary"
            ) from error

        packet_struct = PACKET_STRUCTS[log_type]
        packet_end = offset + packet_struct.size
        if packet_end > byte_count:
            message = _truncated_packet_message(
                offset=offset,
                log_type=log_type,
                expected=packet_struct.size,
                actual=byte_count - offset,
            )
            if salvage_truncated_tail:
                recovery_offset = _find_recovery_offset(data, offset + 1)
                if recovery_offset is not None:
                    skipped = recovery_offset - offset
                    result.warnings.append(
                        message
                        + f"; skipped {skipped:,} damaged byte(s) and resumed at "
                        f"0x{recovery_offset:X}"
                    )
                    offset = recovery_offset
                    continue
                result.warnings.append(message + "; ignored incomplete tail")
                break
            raise LogParseError(message)

        values = packet_struct.unpack_from(data, offset)
        if not _packet_values_are_plausible(log_type, values):
            message = (
                f"implausible {PACKET_DISPLAY_NAMES[log_type]} packet at byte "
                f"offset 0x{offset:X}"
            )
            if salvage_truncated_tail:
                recovery_offset = _find_recovery_offset(data, offset + 1)
                if recovery_offset is not None:
                    skipped = recovery_offset - offset
                    result.warnings.append(
                        message
                        + f"; skipped {skipped:,} damaged byte(s) and resumed at "
                        f"0x{recovery_offset:X}"
                    )
                    offset = recovery_offset
                    continue
                result.warnings.append(message + "; ignored unparseable tail")
                break
            raise LogParseError(message)

        result.records.append(
            PacketRecord(
                packet_index=packet_index,
                byte_offset=offset,
                log_type=log_type,
            )
        )

        if log_type == LogType.FSM_LOG_DATA:
            _, state, pyro_mask, yaw_command, pitch_command, timestamp_us = values
            result.fsm.append(
                FsmSample(
                    packet_index=packet_index,
                    timestamp_us=timestamp_us,
                    state=state,
                    pyro_mask=pyro_mask,
                    yaw_command=yaw_command,
                    pitch_command=pitch_command,
                )
            )
        elif log_type == LogType.ADIS_LOG_DATA:
            (
                _,
                accel_x,
                accel_y,
                accel_z,
                gyro_x,
                gyro_y,
                gyro_z,
                imu_status,
                timestamp_us,
            ) = values
            result.adis.append(
                AdisSample(
                    packet_index=packet_index,
                    timestamp_us=timestamp_us,
                    accel_x_mps2=accel_x,
                    accel_y_mps2=accel_y,
                    accel_z_mps2=accel_z,
                    gyro_x_dps=gyro_x,
                    gyro_y_dps=gyro_y,
                    gyro_z_dps=gyro_z,
                    imu_status=imu_status,
                )
            )
        elif log_type == LogType.LPS25HBTR_ALTITUDE_DATA:
            _, altitude_m, timestamp_us = values
            result.altitude.append(
                AltitudeSample(
                    packet_index=packet_index,
                    timestamp_us=timestamp_us,
                    altitude_m=altitude_m,
                )
            )
        else:
            (
                _,
                gyro_x,
                gyro_y,
                gyro_z,
                accel_x,
                accel_y,
                accel_z,
                sensor_timestamp_s,
            ) = values
            result.lsm6dsv.append(
                Lsm6dsvSample(
                    packet_index=packet_index,
                    sensor_timestamp_s=sensor_timestamp_s,
                    gyro_x_rads=gyro_x,
                    gyro_y_rads=gyro_y,
                    gyro_z_rads=gyro_z,
                    accel_x_mps2=accel_x,
                    accel_y_mps2=accel_y,
                    accel_z_mps2=accel_z,
                )
            )

        offset = packet_end
        packet_index += 1

    if result.packet_count == 0:
        raise LogParseError(f"{path} contains no complete log packets")
    return result


def _system_packet_times(log: FlightLog) -> list[tuple[int, float]]:
    times: list[tuple[int, float]] = []
    times.extend(
        (sample.packet_index, sample.timestamp_us / MICROSECONDS_PER_SECOND)
        for sample in log.fsm
    )
    times.extend(
        (sample.packet_index, sample.timestamp_us / MICROSECONDS_PER_SECOND)
        for sample in log.adis
    )
    times.extend(
        (sample.packet_index, sample.timestamp_us / MICROSECONDS_PER_SECOND)
        for sample in log.altitude
    )
    times.sort()
    return times


def _contiguous_lsm_groups(samples: Sequence[Lsm6dsvSample]) -> list[list[Lsm6dsvSample]]:
    groups: list[list[Lsm6dsvSample]] = []
    for sample in samples:
        if not groups or sample.packet_index != groups[-1][-1].packet_index + 1:
            groups.append([sample])
        else:
            groups[-1].append(sample)
    return groups


def _detect_segment_starts(log: FlightLog) -> list[int]:
    """Locate appended boot sessions from large timestamp regressions."""

    reset_candidates: list[int] = []
    timestamp_streams: list[list[tuple[int, float]]] = [
        _system_packet_times(log),
        [
            (sample.packet_index, sample.sensor_timestamp_s)
            for sample in log.lsm6dsv
        ],
    ]
    for timestamp_stream in timestamp_streams:
        previous_time: float | None = None
        for packet_index, timestamp_s in timestamp_stream:
            if not math.isfinite(timestamp_s):
                continue
            if previous_time is not None and timestamp_s < previous_time - 2.0:
                reset_candidates.append(packet_index)
            previous_time = timestamp_s

    # The two clocks may expose the same reboot several FIFO runs apart.  Merge
    # nearby detections and keep the earliest packet as the session boundary.
    starts = [0]
    for candidate in sorted(set(reset_candidates)):
        if candidate <= 0:
            continue
        if len(starts) > 1 and candidate - starts[-1] <= 512:
            starts[-1] = min(starts[-1], candidate)
        else:
            starts.append(candidate)
    return starts


def _segment_lsm_alignment(
    log: FlightLog, start: int, end: int
) -> tuple[float, list[float]]:
    system_times = [
        item for item in _system_packet_times(log) if start <= item[0] < end
    ]
    lsm_samples = [
        sample for sample in log.lsm6dsv if start <= sample.packet_index < end
    ]
    if not lsm_samples or not system_times:
        return 0.0, []

    system_indices = [item[0] for item in system_times]
    candidates: list[float] = []
    for group in _contiguous_lsm_groups(lsm_samples):
        finite_group = [
            sample for sample in group if math.isfinite(sample.sensor_timestamp_s)
        ]
        if not finite_group:
            continue
        first = finite_group[0]
        last = finite_group[-1]
        next_position = bisect_right(system_indices, last.packet_index)
        if next_position < len(system_times):
            candidate = system_times[next_position][1] - last.sensor_timestamp_s
        else:
            previous_position = bisect_left(system_indices, first.packet_index) - 1
            if previous_position < 0:
                continue
            candidate = system_times[previous_position][1] - first.sensor_timestamp_s
        if math.isfinite(candidate):
            candidates.append(candidate)

    if candidates:
        return statistics.median(candidates), candidates
    first_lsm_time = next(
        (
            sample.sensor_timestamp_s
            for sample in lsm_samples
            if math.isfinite(sample.sensor_timestamp_s)
        ),
        None,
    )
    if first_lsm_time is None:
        return 0.0, []
    return system_times[0][1] - first_lsm_time, []


def estimate_lsm_clock_alignment(log: FlightLog) -> ClockAlignment:
    """Build a continuous timeline across every appended boot session.

    Each boot has an independent system clock and LSM6DSV sensor clock.  The
    LSM offset is estimated separately within each boot, then timestamp-reset
    segments are concatenated in file order instead of being overlaid.
    """

    segment_starts = _detect_segment_starts(log)
    segment_ends = segment_starts[1:] + [log.packet_count]
    system_time_by_packet = dict(_system_packet_times(log))
    lsm_time_by_packet = {
        sample.packet_index: sample.sensor_timestamp_s for sample in log.lsm6dsv
    }

    packet_times_s: dict[int, float] = {}
    continuous_segment_starts: list[float] = []
    segment_offsets: list[float] = []
    all_candidates: list[float] = []
    previous_segment_end: float | None = None

    for start, end in zip(segment_starts, segment_ends, strict=True):
        lsm_offset, candidates = _segment_lsm_alignment(log, start, end)
        segment_offsets.append(lsm_offset)
        all_candidates.extend(candidates)

        raw_times: dict[int, float] = {}
        for packet_index in range(start, end):
            if packet_index in system_time_by_packet:
                raw_times[packet_index] = system_time_by_packet[packet_index]
            elif packet_index in lsm_time_by_packet:
                raw_times[packet_index] = lsm_time_by_packet[packet_index] + lsm_offset

        finite_raw_times = [
            value for value in raw_times.values() if math.isfinite(value)
        ]
        if not finite_raw_times:
            continue
        raw_start = min(finite_raw_times)
        raw_end = max(finite_raw_times)
        if previous_segment_end is None:
            segment_shift = 0.0
        else:
            segment_shift = previous_segment_end + 0.001 - raw_start

        for packet_index, raw_time in raw_times.items():
            if math.isfinite(raw_time):
                packet_times_s[packet_index] = raw_time + segment_shift
        continuous_start = raw_start + segment_shift
        continuous_end = raw_end + segment_shift
        continuous_segment_starts.append(continuous_start)
        previous_segment_end = continuous_end

    if not packet_times_s:
        raise LogParseError("the log contains no finite timestamps")

    median_offset = statistics.median(segment_offsets) if segment_offsets else 0.0
    if all_candidates:
        candidate_median = statistics.median(all_candidates)
        mad = statistics.median(
            abs(candidate - candidate_median) for candidate in all_candidates
        )
    else:
        mad = None
    return ClockAlignment(
        offset_s=median_offset,
        candidate_count=len(all_candidates),
        median_absolute_deviation_s=mad,
        packet_times_s=packet_times_s,
        segment_start_packet_indices=tuple(segment_starts),
        segment_start_times_s=tuple(continuous_segment_starts),
    )


def _all_aligned_times(log: FlightLog, alignment: ClockAlignment) -> list[float]:
    del log
    return [
        value for value in alignment.packet_times_s.values() if math.isfinite(value)
    ]


def choose_time_reference(
    log: FlightLog, alignment: ClockAlignment, requested: str
) -> TimeReference:
    all_times = _all_aligned_times(log, alignment)
    if not all_times:
        raise LogParseError("the log contains no finite timestamps")

    if requested == "raw":
        return TimeReference(
            0.0, "Continuous recording timestamp (s)", "continuous recording clock"
        )

    if requested == "launch":
        ascent_times = [
            alignment.packet_times_s[sample.packet_index]
            for sample in log.fsm
            if sample.state == FsmState.ASCENT
            and sample.packet_index in alignment.packet_times_s
        ]
        if ascent_times:
            return TimeReference(
                min(ascent_times), "Time from launch (s)", "first logged ASCENT state"
            )

    return TimeReference(
        min(all_times),
        "Time from first recorded sample (s)",
        "first recorded sample",
    )


def _packet_time_map(
    log: FlightLog, alignment: ClockAlignment, reference: TimeReference
) -> dict[int, float]:
    del log
    return {
        packet_index: timestamp_s - reference.origin_s
        for packet_index, timestamp_s in alignment.packet_times_s.items()
    }


def _finite_pairs(
    times: Iterable[float], values: Iterable[float | int]
) -> list[tuple[float, float | int]]:
    pairs = [
        (time, value)
        for time, value in zip(times, values, strict=True)
        if math.isfinite(time) and math.isfinite(float(value))
    ]
    pairs.sort(key=lambda item: item[0])
    return pairs


def _format_general(value: float) -> str:
    if value == 0:
        return "0"
    if abs(value) >= 10_000 or abs(value) < 0.001:
        return f"{value:.6g}"
    return f"{value:.6f}".rstrip("0").rstrip(".")


def _format_integer(value: float) -> str:
    return str(int(round(value)))


def _format_status(value: float) -> str:
    return f"0x{int(round(value)) & 0xFFFF:04X}"


def _format_fsm_state(value: float) -> str:
    state_value = int(round(value))
    try:
        return f"{state_value} ({FsmState(state_value).name})"
    except ValueError:
        return str(state_value)


def create_visualization(
    log: FlightLog,
    alignment: ClockAlignment,
    reference: TimeReference,
) -> Any:
    """Create the complete interactive Matplotlib dashboard."""

    import matplotlib.pyplot as plt
    from matplotlib.ticker import FuncFormatter
    from matplotlib.widgets import Button, RangeSlider, Slider

    figure, axes_array = plt.subplots(
        10,
        1,
        figsize=(16, 11),
        sharex=True,
    )
    axes = list(axes_array)
    (
        packet_axis,
        state_axis,
        command_axis,
        altitude_axis,
        adis_accel_axis,
        adis_gyro_axis,
        adis_status_axis,
        lsm_accel_axis,
        lsm_gyro_axis,
        interval_axis,
    ) = axes

    packet_times = _packet_time_map(log, alignment, reference)
    finite_packet_times = [time for time in packet_times.values() if math.isfinite(time)]
    if not finite_packet_times:
        raise LogParseError("the log contains no finite timestamps to plot")
    time_min = min(finite_packet_times)
    time_max = max(finite_packet_times)
    if time_max <= time_min:
        time_max = time_min + 1.0

    hover_formatters: dict[Any, Callable[[float], str]] = {}

    def add_line(
        axis: Any,
        times: Iterable[float],
        values: Iterable[float | int],
        label: str,
        *,
        formatter: Callable[[float], str] = _format_general,
        drawstyle: str = "default",
        marker: str = ".",
        linewidth: float = 0.9,
        markersize: float = 2.0,
        **style: Any,
    ) -> Any | None:
        pairs = _finite_pairs(times, values)
        if not pairs:
            return None
        x_values = [pair[0] for pair in pairs]
        y_values = [pair[1] for pair in pairs]
        (line,) = axis.plot(
            x_values,
            y_values,
            label=label,
            drawstyle=drawstyle,
            marker=marker,
            linewidth=linewidth,
            markersize=markersize,
            **style,
        )
        hover_formatters[line] = formatter
        return line

    for log_type in LogType:
        records = [record for record in log.records if record.log_type == log_type]
        add_line(
            packet_axis,
            (packet_times[record.packet_index] for record in records),
            (int(log_type) for _ in records),
            PACKET_DISPLAY_NAMES[log_type],
            formatter=lambda _value, name=PACKET_DISPLAY_NAMES[log_type]: name,
            marker="|",
            linewidth=0.0,
            markersize=8.0,
        )
    packet_axis.set_yticks(
        [int(log_type) for log_type in LogType],
        [PACKET_DISPLAY_NAMES[log_type] for log_type in LogType],
    )
    packet_axis.set_ylabel("Packets")
    packet_axis.set_title("Packet coverage (one mark per packet)", loc="left")

    fsm_times = [
        packet_times.get(sample.packet_index, math.nan) for sample in log.fsm
    ]
    add_line(
        state_axis,
        fsm_times,
        (sample.state for sample in log.fsm),
        "FSM state",
        formatter=_format_fsm_state,
        drawstyle="steps-post",
        marker="o",
        markersize=2.5,
    )
    add_line(
        state_axis,
        fsm_times,
        (sample.pyro_mask for sample in log.fsm),
        "Raw pyro mask",
        formatter=_format_integer,
        drawstyle="steps-post",
        marker="",
    )
    add_line(
        state_axis,
        fsm_times,
        (sample.pyro_1 for sample in log.fsm),
        "Pyro 1",
        formatter=_format_integer,
        drawstyle="steps-post",
        marker="",
        linestyle="--",
    )
    add_line(
        state_axis,
        fsm_times,
        (sample.pyro_2 for sample in log.fsm),
        "Pyro 2",
        formatter=_format_integer,
        drawstyle="steps-post",
        marker="",
        linestyle=":",
    )
    state_axis.set_yticks(
        list(range(len(FsmState))),
        [state.name for state in FsmState],
    )
    state_axis.set_ylabel("State / bits")
    state_axis.set_title("Flight state and pyrotechnic outputs", loc="left")

    add_line(
        command_axis,
        fsm_times,
        (sample.yaw_command for sample in log.fsm),
        "Yaw command",
    )
    add_line(
        command_axis,
        fsm_times,
        (sample.pitch_command for sample in log.fsm),
        "Pitch command",
    )
    command_axis.set_ylabel("Firmware units")
    command_axis.set_title("Control commands", loc="left")

    altitude_times = [
        packet_times.get(sample.packet_index, math.nan) for sample in log.altitude
    ]
    add_line(
        altitude_axis,
        altitude_times,
        (sample.altitude_m for sample in log.altitude),
        "Altitude",
    )
    altitude_axis.set_ylabel("m")
    altitude_axis.set_title("LPS25HBTR altitude", loc="left")

    adis_times = [
        packet_times.get(sample.packet_index, math.nan) for sample in log.adis
    ]
    for axis_name in ("x", "y", "z"):
        add_line(
            adis_accel_axis,
            adis_times,
            (
                getattr(sample, f"accel_{axis_name}_mps2")
                for sample in log.adis
            ),
            f"a{axis_name}",
        )
    adis_accel_axis.set_ylabel("m/s²")
    adis_accel_axis.set_title("ADIS16500 acceleration", loc="left")

    for axis_name in ("x", "y", "z"):
        add_line(
            adis_gyro_axis,
            adis_times,
            (getattr(sample, f"gyro_{axis_name}_dps") for sample in log.adis),
            f"ω{axis_name}",
        )
    adis_gyro_axis.set_ylabel("deg/s")
    adis_gyro_axis.set_title("ADIS16500 angular rate", loc="left")

    add_line(
        adis_status_axis,
        adis_times,
        (sample.imu_status for sample in log.adis),
        "Raw IMU status",
        formatter=_format_status,
        drawstyle="steps-post",
        marker="o",
        markersize=2.5,
    )
    adis_status_axis.yaxis.set_major_formatter(
        FuncFormatter(lambda value, _position: _format_status(value))
    )
    adis_status_axis.set_ylabel("16-bit word")
    adis_status_axis.set_title(
        "ADIS16500 diagnostic status (firmware validity mask: 0x07FE)", loc="left"
    )

    lsm_times = [
        packet_times.get(sample.packet_index, math.nan) for sample in log.lsm6dsv
    ]
    for axis_name in ("x", "y", "z"):
        add_line(
            lsm_accel_axis,
            lsm_times,
            (
                getattr(sample, f"accel_{axis_name}_mps2")
                for sample in log.lsm6dsv
            ),
            f"a{axis_name}",
        )
    lsm_accel_axis.set_ylabel("m/s²")
    lsm_accel_axis.set_title("LSM6DSV acceleration", loc="left")

    for axis_name in ("x", "y", "z"):
        add_line(
            lsm_gyro_axis,
            lsm_times,
            (getattr(sample, f"gyro_{axis_name}_rads") for sample in log.lsm6dsv),
            f"ω{axis_name}",
        )
    lsm_gyro_axis.set_ylabel("rad/s")
    lsm_gyro_axis.set_title("LSM6DSV angular rate", loc="left")

    timestamp_series: list[tuple[str, list[float]]] = [
        ("FSM", fsm_times),
        ("ADIS16500", adis_times),
        ("LPS25HBTR", altitude_times),
        ("LSM6DSV", lsm_times),
    ]
    for name, times in timestamp_series:
        delta_times_ms = [
            (times[index] - times[index - 1]) * 1_000.0
            for index in range(1, len(times))
        ]
        add_line(
            interval_axis,
            times[1:],
            delta_times_ms,
            f"{name} Δt",
            marker=".",
            linewidth=0.7,
        )
    interval_axis.set_yscale("symlog", linthresh=0.001)
    interval_axis.set_ylabel("Δt (ms)")
    interval_axis.set_title(
        "Recorded timestamp spacing (spikes reveal gaps; nonpositive values reveal regressions)",
        loc="left",
    )
    for axis in axes:
        axis.grid(True, which="both", linewidth=0.4, alpha=0.35)
        if not axis.lines:
            axis.text(
                0.5,
                0.5,
                "No packets of this type",
                transform=axis.transAxes,
                ha="center",
                va="center",
                color="0.45",
            )

    segment_boundaries = [
        timestamp_s - reference.origin_s
        for timestamp_s in alignment.segment_start_times_s[1:]
    ]
    for axis in axes:
        for boundary in segment_boundaries:
            axis.axvline(
                boundary,
                color="0.35",
                linewidth=0.8,
                linestyle="--",
                alpha=0.55,
                label="_session_boundary",
            )

    legend_to_line: dict[Any, Any] = {}
    for axis in axes:
        handles, labels = axis.get_legend_handles_labels()
        if not handles:
            continue
        legend = axis.legend(
            handles,
            labels,
            loc="upper right",
            ncols=min(4, len(handles)),
            fontsize="small",
        )
        for legend_line, plotted_line in zip(legend.get_lines(), handles, strict=True):
            legend_line.set_picker(7)
            legend_to_line[legend_line] = plotted_line

    duration = max(finite_packet_times) - min(finite_packet_times)
    count_summary = "  |  ".join(
        f"{PACKET_DISPLAY_NAMES[log_type]}: {log.count(log_type):,}"
        for log_type in LogType
    )
    figure.suptitle(
        f"{log.path.name} — {log.packet_count:,} packets, {duration:.3f} s, "
        f"{len(alignment.segment_start_times_s)} session(s)\n"
        f"{count_summary}",
        fontsize=13,
    )

    alignment_note = ""
    if log.lsm6dsv:
        alignment_note = (
            f"  Median per-session LSM clock offset: {alignment.offset_s:+.6f} s "
            f"from {alignment.candidate_count} FIFO run(s)."
        )
    instruction_text = figure.text(
        0.13,
        0.067,
        "Wheel: scroll panels  •  Ctrl/Cmd+wheel: zoom time  •  "
        "Bottom slider: select time window  •  "
        "Hover: inspect nearest sample  •  Click a legend item: show/hide  •  "
        "Dashed lines: reboot/session boundaries  •  Toolbar: pan/box zoom/export."
        + alignment_note,
        fontsize=9,
    )

    slider_axis = figure.add_axes((0.15, 0.027, 0.65, 0.018))
    time_slider = RangeSlider(
        slider_axis,
        "Time window",
        time_min,
        time_max,
        valinit=(time_min, time_max),
        valfmt="%.3f s",
    )
    reset_axis = figure.add_axes((0.86, 0.018, 0.08, 0.035))
    reset_button = Button(reset_axis, "Full range")

    panels_per_view = 4
    last_first_panel = len(axes) - panels_per_view
    panel_slider_axis = figure.add_axes((0.955, 0.14, 0.014, 0.74))
    panel_slider = Slider(
        panel_slider_axis,
        "Panel",
        1,
        last_first_panel + 1,
        valinit=1,
        valstep=1,
        valfmt="%0.0f",
        orientation="vertical",
    )
    panel_slider_axis.invert_yaxis()

    viewport_left = 0.13
    viewport_right = 0.93
    viewport_bottom = 0.12
    viewport_top = 0.90
    viewport_gap = 0.045
    panel_height = (
        viewport_top
        - viewport_bottom
        - viewport_gap * (panels_per_view - 1)
    ) / panels_per_view
    panel_positions = [
        (
            viewport_left,
            viewport_top - (slot + 1) * panel_height - slot * viewport_gap,
            viewport_right - viewport_left,
            panel_height,
        )
        for slot in range(panels_per_view)
    ]

    def update_panel_view(first_panel_number: float) -> None:
        first_panel = int(round(first_panel_number)) - 1
        first_panel = max(0, min(last_first_panel, first_panel))
        last_panel = first_panel + panels_per_view - 1
        for index, axis in enumerate(axes):
            is_visible = first_panel <= index <= last_panel
            axis.set_visible(is_visible)
            if not is_visible:
                continue
            slot = index - first_panel
            axis.set_position(panel_positions[slot])
            is_bottom_panel = index == last_panel
            axis.tick_params(axis="x", labelbottom=is_bottom_panel)
            axis.set_xlabel(reference.axis_label if is_bottom_panel else "")
        figure.canvas.draw_idle()

    panel_slider.on_changed(update_panel_view)
    update_panel_view(1)

    def prepare_complete_export() -> Callable[[], None]:
        """Temporarily lay out every panel for command-line static export."""

        original_size = tuple(figure.get_size_inches())
        selected_first_panel = panel_slider.val
        instruction_text.set_visible(False)
        slider_axis.set_visible(False)
        reset_axis.set_visible(False)
        panel_slider_axis.set_visible(False)
        figure.set_size_inches(16, 24, forward=False)

        export_left = 0.10
        export_right = 0.98
        export_bottom = 0.025
        export_top = 0.95
        export_gap = 0.013
        export_height = (
            export_top - export_bottom - export_gap * (len(axes) - 1)
        ) / len(axes)
        for index, axis in enumerate(axes):
            axis.set_visible(True)
            axis.set_position(
                (
                    export_left,
                    export_top - (index + 1) * export_height - index * export_gap,
                    export_right - export_left,
                    export_height,
                )
            )
            is_bottom_panel = index == len(axes) - 1
            axis.tick_params(axis="x", labelbottom=is_bottom_panel)
            axis.set_xlabel(reference.axis_label if is_bottom_panel else "")

        def restore_viewport() -> None:
            figure.set_size_inches(*original_size, forward=False)
            instruction_text.set_visible(True)
            slider_axis.set_visible(True)
            reset_axis.set_visible(True)
            panel_slider_axis.set_visible(True)
            update_panel_view(selected_first_panel)

        return restore_viewport

    axes[0].set_xlim(time_min, time_max)

    def update_time_window(values: tuple[float, float]) -> None:
        lower, upper = values
        if upper > lower:
            axes[0].set_xlim(lower, upper)
            figure.canvas.draw_idle()

    time_slider.on_changed(update_time_window)

    def reset_time_window(_event: Any) -> None:
        time_slider.set_val((time_min, time_max))

    reset_button.on_clicked(reset_time_window)

    def scroll_panels_or_zoom(event: Any) -> None:
        if event.inaxes not in axes or event.xdata is None:
            return

        modifier = (event.key or "").lower()
        if modifier not in {"control", "ctrl", "cmd", "command", "super"}:
            direction = -1 if event.button == "up" else 1
            new_first_panel = int(round(panel_slider.val)) + direction
            new_first_panel = max(
                1, min(last_first_panel + 1, new_first_panel)
            )
            if new_first_panel != int(round(panel_slider.val)):
                panel_slider.set_val(new_first_panel)
            return

        current_min, current_max = axes[0].get_xlim()
        scale = 0.80 if event.button == "up" else 1.25
        new_min = event.xdata - (event.xdata - current_min) * scale
        new_max = event.xdata + (current_max - event.xdata) * scale
        new_min = max(time_min, new_min)
        new_max = min(time_max, new_max)
        if new_max - new_min > max((time_max - time_min) * 1e-9, 1e-12):
            time_slider.set_val((new_min, new_max))

    def toggle_legend_item(event: Any) -> None:
        plotted_line = legend_to_line.get(event.artist)
        if plotted_line is None:
            return
        visible = not plotted_line.get_visible()
        plotted_line.set_visible(visible)
        event.artist.set_alpha(1.0 if visible else 0.25)
        figure.canvas.draw_idle()

    annotations: dict[Any, Any] = {}
    for axis in axes:
        annotation = axis.annotate(
            "",
            xy=(0, 0),
            xytext=(10, 10),
            textcoords="offset points",
            bbox={"boxstyle": "round", "fc": "white", "alpha": 0.92},
            arrowprops={"arrowstyle": "->"},
            zorder=20,
        )
        annotation.set_visible(False)
        annotations[axis] = annotation

    def hide_annotations() -> bool:
        changed = False
        for annotation in annotations.values():
            if annotation.get_visible():
                annotation.set_visible(False)
                changed = True
        return changed

    def hover_nearest_sample(event: Any) -> None:
        if event.inaxes not in axes or event.xdata is None or event.x is None or event.y is None:
            if hide_annotations():
                figure.canvas.draw_idle()
            return

        axis = event.inaxes
        best: tuple[float, Any, int] | None = None
        for line in axis.lines:
            if not line.get_visible() or line.get_label() == "_session_boundary":
                continue
            x_values = line.get_xdata(orig=False)
            y_values = line.get_ydata(orig=False)
            if len(x_values) == 0:
                continue
            position = bisect_left(x_values, event.xdata)
            for candidate in (position - 1, position):
                if candidate < 0 or candidate >= len(x_values):
                    continue
                x_value = float(x_values[candidate])
                y_value = float(y_values[candidate])
                if not math.isfinite(x_value) or not math.isfinite(y_value):
                    continue
                pixel_x, pixel_y = axis.transData.transform((x_value, y_value))
                distance = math.hypot(pixel_x - event.x, pixel_y - event.y)
                if best is None or distance < best[0]:
                    best = (distance, line, candidate)

        if best is None or best[0] > 14.0:
            if hide_annotations():
                figure.canvas.draw_idle()
            return

        _, line, index = best
        x_value = float(line.get_xdata(orig=False)[index])
        y_value = float(line.get_ydata(orig=False)[index])
        formatter = hover_formatters.get(line, _format_general)
        hide_annotations()
        annotation = annotations[axis]
        annotation.xy = (x_value, y_value)
        annotation.set_text(
            f"{line.get_label()}\n{reference.axis_label}: {x_value:.6f}\n"
            f"Value: {formatter(y_value)}"
        )
        annotation.set_visible(True)
        figure.canvas.draw_idle()

    figure.canvas.mpl_connect("scroll_event", scroll_panels_or_zoom)
    figure.canvas.mpl_connect("pick_event", toggle_legend_item)
    figure.canvas.mpl_connect("motion_notify_event", hover_nearest_sample)

    manager = getattr(figure.canvas, "manager", None)
    if manager is not None and hasattr(manager, "set_window_title"):
        manager.set_window_title(f"Flight log: {log.path.name}")

    # Keep widgets alive for as long as the figure is alive.
    figure._flight_log_widgets = (  # type: ignore[attr-defined]
        time_slider,
        reset_button,
        panel_slider,
    )
    figure._flight_log_prepare_complete_export = (  # type: ignore[attr-defined]
        prepare_complete_export
    )
    return figure


def print_summary(
    log: FlightLog, alignment: ClockAlignment, reference: TimeReference
) -> None:
    print(f"Parsed {log.packet_count:,} packets from {log.path} ({log.byte_count:,} bytes)")
    final_record = log.records[-1]
    final_byte = final_record.byte_offset + PACKET_STRUCTS[final_record.log_type].size
    print(f"Last decoded packet ends at byte {final_byte:,} of {log.byte_count:,}")
    print(f"Detected {len(alignment.segment_start_times_s)} boot/session segment(s)")
    for log_type in LogType:
        print(f"  {PACKET_DISPLAY_NAMES[log_type]:12s} {log.count(log_type):10,d}")
    if log.fsm:
        print("FSM state counts:")
        for state in FsmState:
            count = sum(sample.state == state for sample in log.fsm)
            print(f"  {state.name:16s} {count:10,d}")
        if not any(sample.state == FsmState.ASCENT for sample in log.fsm):
            print(
                "Warning: the decoded file contains no FSM ASCENT packets",
                file=sys.stderr,
            )
    print(f"Time origin: {reference.description}")
    if log.lsm6dsv:
        uncertainty = ""
        if alignment.median_absolute_deviation_s is not None:
            uncertainty = (
                f", median absolute deviation "
                f"{alignment.median_absolute_deviation_s:.6f} s"
            )
        print(
            f"Median per-session LSM6DSV clock alignment: {alignment.offset_s:+.6f} s "
            f"from {alignment.candidate_count} FIFO run(s){uncertainty}"
        )
    for warning in log.warnings:
        print(f"Warning: {warning}", file=sys.stderr)


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Parse the raw binary stream written by core/src/master_task.c and "
            "plot every logged field over the complete recording."
        )
    )
    parser.add_argument("binary_file", type=Path, help="raw binary flight-log file")
    parser.add_argument(
        "--origin",
        choices=("launch", "first", "raw"),
        default="launch",
        help=(
            "x-axis origin: first ASCENT packet when available (launch, default), "
            "first sample, or the unshifted continuous recording clock"
        ),
    )
    parser.add_argument(
        "--save",
        type=Path,
        metavar="IMAGE",
        help="also save the complete figure (for example .png, .pdf, or .svg)",
    )
    parser.add_argument(
        "--dpi",
        type=int,
        default=180,
        help="raster output resolution used with --save (default: 180)",
    )
    parser.add_argument(
        "--no-show",
        action="store_true",
        help="do not open the interactive window; normally used with --save",
    )
    parser.add_argument(
        "--salvage-truncated-tail",
        action="store_true",
        help=(
            "recover after damaged bytes by requiring a plausible run of packets; "
            "all skipped or ignored bytes are reported"
        ),
    )
    return parser.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)

    if args.no_show and args.save is None:
        print("error: --no-show requires --save", file=sys.stderr)
        return 2
    if args.dpi <= 0:
        print("error: --dpi must be positive", file=sys.stderr)
        return 2

    try:
        log = parse_flight_log(
            args.binary_file,
            salvage_truncated_tail=args.salvage_truncated_tail,
        )
        alignment = estimate_lsm_clock_alignment(log)
        reference = choose_time_reference(log, alignment, args.origin)
    except (OSError, LogParseError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 2

    try:
        import matplotlib

        if args.no_show:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print(
            "error: matplotlib is required; install the project's Python dependencies",
            file=sys.stderr,
        )
        return 2

    try:
        figure = create_visualization(log, alignment, reference)
        print_summary(log, alignment, reference)
        if args.save is not None:
            prepare_export = figure._flight_log_prepare_complete_export  # type: ignore[attr-defined]
            restore_viewport = prepare_export()
            try:
                figure.savefig(args.save, dpi=args.dpi, bbox_inches="tight")
            finally:
                restore_viewport()
            print(f"Saved {args.save}")
        if not args.no_show:
            plt.show()
        else:
            plt.close(figure)
    except (OSError, LogParseError, ValueError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 2

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
