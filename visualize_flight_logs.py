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
    """Constant used to put the LSM6DSV sensor clock on the system clock."""

    offset_s: float
    candidate_count: int
    median_absolute_deviation_s: float | None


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


def parse_flight_log(path: Path, *, salvage_truncated_tail: bool = False) -> FlightLog:
    """Parse every packet from *path* without making alignment assumptions."""

    byte_count = path.stat().st_size
    result = FlightLog(path=path, byte_count=byte_count)

    with path.open("rb") as stream:
        offset = 0
        packet_index = 0
        while True:
            tag_bytes = stream.read(1)
            if not tag_bytes:
                break

            tag_value = tag_bytes[0]
            try:
                log_type = LogType(tag_value)
            except ValueError as error:
                raise LogParseError(
                    f"unknown log tag 0x{tag_value:02X} at byte offset 0x{offset:X}; "
                    "the format has no frame marker, so safe resynchronization is "
                    "not possible"
                ) from error

            packet_struct = PACKET_STRUCTS[log_type]
            remainder = stream.read(packet_struct.size - 1)
            if len(remainder) != packet_struct.size - 1:
                message = _truncated_packet_message(
                    offset=offset,
                    log_type=log_type,
                    expected=packet_struct.size,
                    actual=1 + len(remainder),
                )
                if salvage_truncated_tail:
                    result.warnings.append(message + "; ignored incomplete tail")
                    break
                raise LogParseError(message)

            values = packet_struct.unpack(tag_bytes + remainder)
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

            offset += packet_struct.size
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


def estimate_lsm_clock_alignment(log: FlightLog) -> ClockAlignment:
    """Estimate a constant LSM-to-system clock offset from packet ordering.

    LSM6DSV packets contain the sensor's free-running timestamp but no system
    timestamp.  ``master_task`` writes a FIFO run and then writes a system-
    timestamped FSM packet later in the same loop.  For every such run, the
    next system timestamp gives a close offset estimate.  Their median is
    robust to loop-time jitter while preserving every sensor time interval.
    """

    if not log.lsm6dsv:
        return ClockAlignment(0.0, 0, None)

    system_times = _system_packet_times(log)
    if not system_times:
        return ClockAlignment(0.0, 0, None)

    system_indices = [item[0] for item in system_times]
    candidates: list[float] = []

    for group in _contiguous_lsm_groups(log.lsm6dsv):
        finite_group = [
            sample for sample in group if math.isfinite(sample.sensor_timestamp_s)
        ]
        if not finite_group:
            continue
        first = finite_group[0]
        last = finite_group[-1]
        next_position = bisect_right(system_indices, last.packet_index)
        if next_position < len(system_times):
            next_system_time = system_times[next_position][1]
            candidate = next_system_time - last.sensor_timestamp_s
            if math.isfinite(candidate):
                candidates.append(candidate)
            continue

        previous_position = bisect_left(system_indices, first.packet_index) - 1
        if previous_position >= 0:
            previous_system_time = system_times[previous_position][1]
            candidate = previous_system_time - first.sensor_timestamp_s
            if math.isfinite(candidate):
                candidates.append(candidate)

    if not candidates:
        first_finite_lsm_time = next(
            (
                sample.sensor_timestamp_s
                for sample in log.lsm6dsv
                if math.isfinite(sample.sensor_timestamp_s)
            ),
            None,
        )
        if first_finite_lsm_time is None:
            return ClockAlignment(0.0, 0, None)
        offset = system_times[0][1] - first_finite_lsm_time
        return ClockAlignment(offset, 1, None)

    offset = statistics.median(candidates)
    deviations = [abs(candidate - offset) for candidate in candidates]
    mad = statistics.median(deviations) if deviations else None
    return ClockAlignment(offset, len(candidates), mad)


def _all_aligned_times(log: FlightLog, alignment: ClockAlignment) -> list[float]:
    values = [timestamp for _, timestamp in _system_packet_times(log)]
    values.extend(
        sample.sensor_timestamp_s + alignment.offset_s for sample in log.lsm6dsv
    )
    return [value for value in values if math.isfinite(value)]


def choose_time_reference(
    log: FlightLog, alignment: ClockAlignment, requested: str
) -> TimeReference:
    all_times = _all_aligned_times(log, alignment)
    if not all_times:
        raise LogParseError("the log contains no finite timestamps")

    if requested == "raw":
        return TimeReference(0.0, "Raw/aligned timestamp (s)", "raw clock time")

    if requested == "launch":
        ascent_times = [
            sample.timestamp_us / MICROSECONDS_PER_SECOND
            for sample in log.fsm
            if sample.state == FsmState.ASCENT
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


def _system_relative_time(timestamp_us: int, reference: TimeReference) -> float:
    return timestamp_us / MICROSECONDS_PER_SECOND - reference.origin_s


def _lsm_relative_time(
    timestamp_s: float, alignment: ClockAlignment, reference: TimeReference
) -> float:
    return timestamp_s + alignment.offset_s - reference.origin_s


def _packet_time_map(
    log: FlightLog, alignment: ClockAlignment, reference: TimeReference
) -> dict[int, float]:
    times: dict[int, float] = {}
    for sample in log.fsm:
        times[sample.packet_index] = _system_relative_time(sample.timestamp_us, reference)
    for sample in log.adis:
        times[sample.packet_index] = _system_relative_time(sample.timestamp_us, reference)
    for sample in log.altitude:
        times[sample.packet_index] = _system_relative_time(sample.timestamp_us, reference)
    for sample in log.lsm6dsv:
        times[sample.packet_index] = _lsm_relative_time(
            sample.sensor_timestamp_s, alignment, reference
        )
    return times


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
    from matplotlib.widgets import Button, RangeSlider

    figure, axes_array = plt.subplots(
        10,
        1,
        figsize=(16, 21),
        sharex=True,
        gridspec_kw={"height_ratios": [0.8, 1.1, 1, 1, 1, 1, 0.9, 1, 1, 1]},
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

    figure.subplots_adjust(
        left=0.09, right=0.985, top=0.94, bottom=0.085, hspace=0.30
    )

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
        _system_relative_time(sample.timestamp_us, reference) for sample in log.fsm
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
        _system_relative_time(sample.timestamp_us, reference)
        for sample in log.altitude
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
        _system_relative_time(sample.timestamp_us, reference) for sample in log.adis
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
        _lsm_relative_time(sample.sensor_timestamp_s, alignment, reference)
        for sample in log.lsm6dsv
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
    interval_axis.set_xlabel(reference.axis_label)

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
        f"{log.path.name} — {log.packet_count:,} packets, {duration:.3f} s\n"
        f"{count_summary}",
        fontsize=13,
    )

    alignment_note = ""
    if log.lsm6dsv:
        alignment_note = (
            f"  LSM clock offset: {alignment.offset_s:+.6f} s "
            f"from {alignment.candidate_count} FIFO run(s)."
        )
    figure.text(
        0.09,
        0.057,
        "Wheel: zoom at cursor  •  Slider: select time window  •  "
        "Hover: inspect nearest sample  •  Click a legend item: show/hide  •  "
        "Toolbar: pan/box zoom/export."
        + alignment_note,
        fontsize=9,
    )

    slider_axis = figure.add_axes((0.12, 0.025, 0.70, 0.018))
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

    def scroll_zoom(event: Any) -> None:
        if event.inaxes not in axes or event.xdata is None:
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
            if not line.get_visible():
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

    figure.canvas.mpl_connect("scroll_event", scroll_zoom)
    figure.canvas.mpl_connect("pick_event", toggle_legend_item)
    figure.canvas.mpl_connect("motion_notify_event", hover_nearest_sample)

    manager = getattr(figure.canvas, "manager", None)
    if manager is not None and hasattr(manager, "set_window_title"):
        manager.set_window_title(f"Flight log: {log.path.name}")

    # Keep widgets alive for as long as the figure is alive.
    figure._flight_log_widgets = (time_slider, reset_button)  # type: ignore[attr-defined]
    return figure


def print_summary(
    log: FlightLog, alignment: ClockAlignment, reference: TimeReference
) -> None:
    print(f"Parsed {log.packet_count:,} packets from {log.path} ({log.byte_count:,} bytes)")
    for log_type in LogType:
        print(f"  {PACKET_DISPLAY_NAMES[log_type]:12s} {log.count(log_type):10,d}")
    print(f"Time origin: {reference.description}")
    if log.lsm6dsv:
        uncertainty = ""
        if alignment.median_absolute_deviation_s is not None:
            uncertainty = (
                f", median absolute deviation "
                f"{alignment.median_absolute_deviation_s:.6f} s"
            )
        print(
            f"LSM6DSV clock alignment: {alignment.offset_s:+.6f} s "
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
            "first sample, or unshifted raw/aligned clock"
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
        help="plot complete packets before an incomplete final packet",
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
            figure.savefig(args.save, dpi=args.dpi, bbox_inches="tight")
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
