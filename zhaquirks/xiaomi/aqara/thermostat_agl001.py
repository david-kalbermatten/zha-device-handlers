"""Aqara E1 Radiator Thermostat (lumi.airrtc.agl001 / SRTS-A01) Quirk."""

from __future__ import annotations

import math
import struct
import time
from typing import Any, Final

from zha.application.helpers import write_attributes_safe
from zha.application.platforms import AttrConfig, ClusterConfig
from zha.application.platforms.binary_sensor import (
    AqaraThermostatCalibrated,
    AqaraThermostatExternalSensor,
    AqaraThermostatValveAlarm,
    AqaraThermostatWindowOpen,
)
from zha.application.platforms.climate import Thermostat as ZhaThermostat
from zha.application.platforms.climate.const import (
    ZCL_TEMP,
    ClimateEntityFeature,
    HVACMode,
    Preset as ClimatePreset,
)
from zha.application.platforms.number import AqaraThermostatAwayTemp
from zha.application.platforms.select import AqaraThermostatPreset
from zha.application.platforms.sensor import (
    SetpointChangeSourceTimestamp,
    ThermostatHVACAction,
)
from zha.application.platforms.switch import (
    AqaraThermostatChildLock,
    AqaraThermostatValveDetection,
    AqaraThermostatWindowDetection,
)
import zigpy.types as t
from zigpy.typing import UNDEFINED, UndefinedType
from zigpy.zcl import (
    AttributeReadEvent,
    AttributeReportedEvent,
    AttributeUpdatedEvent,
    AttributeWrittenEvent,
    ClusterType,
    foundation,
)
from zigpy.zcl.clusters.general import DeviceTemperature, Ota, QueryNextImageCommand
from zigpy.zcl.clusters.hvac import Thermostat
from zigpy.zcl.foundation import ZCLAttributeDef

from zhaquirks import LocalDataCluster
from zhaquirks.builder import (
    BinarySensorDeviceClass,
    EntityFilter,
    EntityType,
    NumberDeviceClass,
    QuirkBuilder,
    SensorStateClass,
    UnitOfTemperature,
)
from zhaquirks.clusters import CustomCluster
from zhaquirks.xiaomi import (
    BATTERY_PERCENTAGE_REMAINING_ATTRIBUTE,
    LUMI,
    XIAOMI_AQARA_ATTRIBUTE_E1,
    XIAOMI_ATTR_5,
    XiaomiAqaraE1Cluster,
    XiaomiPowerConfiguration,
)

XIAOMI_MANUFACTURER_CODE = 0x115F

ZCL_SYSTEM_MODE = Thermostat.AttributeDefs.system_mode.id

XIAOMI_SYSTEM_MODE_MAP = {
    0: Thermostat.SystemMode.Off,
    1: Thermostat.SystemMode.Heat,
}

FIRMWARE_VERSION = 0x00EE
CALIBRATE = 0x0270
SYSTEM_MODE = 0x0271
PRESET = 0x0272
WINDOW_DETECTION = 0x0273
VALVE_DETECTION = 0x0274
VALVE_ALARM = 0x0275
SCHEDULE_SETTINGS = 0x0276
CHILD_LOCK = 0x0277
AWAY_PRESET_TEMPERATURE = 0x0279
WINDOW_OPEN = 0x027A
CALIBRATED = 0x027B
SCHEDULE = 0x027D
SENSOR = 0x027E
BATTERY_PERCENTAGE = 0x040A
EXTERNAL_TEMPERATURE = 0x1392
SENSOR_LINK = 0xFFF2

# Device reports preset == 3 while in initial setup mode ("F11" on display)
SETUP_MODE_PRESET = 0x03

# Local-only attribute IDs (never read/written directly on the wire)
LOCAL_SETUP_MODE = 0xFFE0
LOCAL_POWER_OUTAGE_COUNT = 0xFFE1

# Aqara 0xFFF2 external sensor framing protocol constants (matching zigbee2mqtt lumi_trv).
# The TRV does not talk directly to a temperature sensor; the coordinator emulates a
# paired sensor using this placeholder IEEE address and pushes temperature frames.
EXTERNAL_SENSOR_IEEE = bytes.fromhex("00158d00019d1b98")
SENSOR_TEMP_CHANNEL_SUFFIX = bytes([0x00, 0x01, 0x00, 0x55])

FRAME_COUNTER_PRIMARY = 0x12
FRAME_COUNTER_SECONDARY = 0x13

FRAME_ACTION_LINK = 0x02
FRAME_ACTION_UNLINK = 0x04
FRAME_ACTION_SET_TEMP = 0x05

# Fixed tails for the two 0xFFF2 link frames (contain GBK-encoded labels used by Aqara
# firmware: "温度" in frame 1 and "设备在线离" in frame 2) and the 12-byte unlink tail.
LINK_TAIL_1 = (
    SENSOR_TEMP_CHANNEL_SUFFIX
    + bytes([0x13, 0x0A, 0x02, 0x00, 0x00, 0x64, 0x04, 0xCE, 0xC2, 0xB6, 0xC8])
    + bytes([0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x3D, 0x64, 0x65])
)
LINK_TAIL_2 = (
    bytes([0x08, 0x00, 0x07, 0xFD])
    + bytes(
        [
            0x16,
            0x0A,
            0x02,
            0x0A,
            0xC9,
            0xE8,
            0xB1,
            0xB8,
            0xD4,
            0xDA,
            0xCF,
            0xDF,
            0xC0,
            0xEB,
        ]
    )
    + bytes([0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x3D, 0x04, 0x65])
)
UNLINK_TAIL = bytes(12)

MIN_EXTERNAL_TEMP_CENTIDEGREES = 0
MAX_EXTERNAL_TEMP_CENTIDEGREES = 5500

DAYS_MAP = {
    "mon": 0x02,
    "tue": 0x04,
    "wed": 0x08,
    "thu": 0x10,
    "fri": 0x20,
    "sat": 0x40,
    "sun": 0x80,
}
NEXT_DAY_FLAG = 1 << 15


class Preset(t.enum8):
    """Aqara E1 TRV operating preset."""

    Manual = 0x00
    Auto = 0x01
    Away = 0x02


AQARA_PRESET_TO_CLIMATE: Final[dict[int, ClimatePreset]] = {
    Preset.Manual: ClimatePreset.NONE,
    Preset.Auto: ClimatePreset.SCHEDULE,
    Preset.Away: ClimatePreset.AWAY,
}
CLIMATE_PRESET_TO_AQARA: Final[dict[str, Preset]] = {
    climate_preset: aqara_preset
    for aqara_preset, climate_preset in AQARA_PRESET_TO_CLIMATE.items()
}


class SensorMode(t.enum8):
    """Aqara E1 TRV temperature sensor source."""

    Internal = 0x00
    External = 0x01


def build_aqara_frame(counter: int, action: int, params: bytes) -> bytes:
    """Wrap params in the Aqara 0xFFF2 vendor-specific frame header."""
    header = bytes([0xAA, 0x71, len(params) + 3, 0x44, counter])
    checksum = (512 - sum(header)) & 0xFF
    return header + bytes([checksum, action, 0x41, len(params)]) + params


def _write_succeeded(
    write_result: list[list[foundation.WriteAttributesStatusRecord]],
) -> bool:
    """Return True if a write_attributes response reports all SUCCESS records."""
    return (
        bool(write_result)
        and isinstance(write_result[0], list)
        and all(
            record.status == foundation.Status.SUCCESS for record in write_result[0]
        )
    )


class ThermostatCluster(CustomCluster, Thermostat):
    """Thermostat cluster."""

    # remove cooling mode
    _CONSTANT_ATTRIBUTES = {
        Thermostat.AttributeDefs.ctrl_sequence_of_oper.id: (
            Thermostat.ControlSequenceOfOperation.Heating_Only
        )
    }

    def _is_system_mode(self, attr: int | str | foundation.ZCLAttributeDef) -> bool:
        """Return True if the attribute identifier refers to system_mode."""
        if attr in (ZCL_SYSTEM_MODE, Thermostat.AttributeDefs.system_mode.name):
            return True
        return (
            isinstance(attr, foundation.ZCLAttributeDef) and attr.id == ZCL_SYSTEM_MODE
        )

    async def read_attributes(
        self,
        attributes: list[int | str | foundation.ZCLAttributeDef],
        **kwargs,
    ) -> Any:
        """Pass reading attributes to Xiaomi cluster if applicable."""
        successful_r, failed_r = {}, {}
        system_mode_attrs = [attr for attr in attributes if self._is_system_mode(attr)]
        remaining_attributes = [
            attr for attr in attributes if not self._is_system_mode(attr)
        ]

        # read system_mode from Xiaomi cluster (can be numeric, string, or ZCLAttributeDef)
        if system_mode_attrs:
            self.debug("Passing 'system_mode' read to Xiaomi cluster")

            (
                opple_success,
                opple_failed,
            ) = await self.endpoint.opple_cluster.read_attributes(
                [SYSTEM_MODE], **kwargs
            )
            # convert Xiaomi system_mode to ZCL attribute, preserving caller keys
            if SYSTEM_MODE in opple_success:
                mapped_value = XIAOMI_SYSTEM_MODE_MAP[opple_success[SYSTEM_MODE]]
                for attr in system_mode_attrs:
                    successful_r[attr] = mapped_value
                # Update the thermostat cluster's cache
                self._update_attribute(ZCL_SYSTEM_MODE, mapped_value)
            elif SYSTEM_MODE in opple_failed:
                for attr in system_mode_attrs:
                    failed_r[attr] = opple_failed[SYSTEM_MODE]
        # read remaining attributes from thermostat cluster
        if remaining_attributes:
            remaining_result = await super().read_attributes(
                remaining_attributes, **kwargs
            )
            successful_r.update(remaining_result[0])
            failed_r.update(remaining_result[1])
        return successful_r, failed_r

    async def write_attributes(
        self,
        attributes: dict[str | int | foundation.ZCLAttributeDef, Any],
        **kwargs,
    ) -> list[list[foundation.WriteAttributesStatusRecord]]:
        """Pass writing attributes to Xiaomi cluster if applicable."""
        result = []
        remaining_attributes = {}
        system_mode_value = None

        # check if system_mode is being written (can be numeric, string, or ZCLAttributeDef)
        for attr, value in attributes.items():
            if self._is_system_mode(attr):
                system_mode_value = value
            else:
                remaining_attributes[attr] = value

        # write system_mode to Xiaomi cluster if applicable
        if system_mode_value is not None:
            self.debug("Passing 'system_mode' write to Xiaomi cluster")
            xiaomi_value = min(int(system_mode_value), 1)
            write_result = await self.endpoint.opple_cluster.write_attributes(
                {SYSTEM_MODE: xiaomi_value}, **kwargs
            )
            result += write_result
            # zigpy doesn't call `_update_attribute` on a successful write, so the
            # Xiaomi cluster can't mirror it: update the thermostat cluster's cache
            # here, but only if the device accepted the write
            if kwargs.get("update_cache", True) and _write_succeeded(write_result):
                self._update_attribute(
                    ZCL_SYSTEM_MODE, XIAOMI_SYSTEM_MODE_MAP[xiaomi_value]
                )

        # write remaining attributes to thermostat cluster
        if remaining_attributes:
            result += await super().write_attributes(remaining_attributes, **kwargs)
        return result


class ScheduleEvent:
    """Schedule event object."""

    _is_next_day = False

    def __init__(self, value, is_next_day=False):
        """Create ScheduleEvent object from bytes or string."""
        if isinstance(value, bytes):
            self._verify_buffer_len(value)
            self._time = self._read_time_from_buf(value)
            self._temp = self._read_temp_from_buf(value)
            self._validate_time(self._time)
            self._validate_temp(self._temp)
        elif isinstance(value, str):
            groups = value.split(",")
            if len(groups) != 2:
                raise ValueError("Time and temperature must contain ',' separator")
            self._time = self._parse_time(groups[0])
            self._temp = self._parse_temp(groups[1])
            self._validate_time(self._time)
            self._validate_temp(self._temp)
        else:
            raise TypeError(
                f"Cannot create ScheduleEvent object from type: {type(value)}"
            )
        self._is_next_day = is_next_day

    @staticmethod
    def _verify_buffer_len(buf):
        if len(buf) != 6:
            raise ValueError("Buffer size must equal 6")

    @staticmethod
    def _read_time_from_buf(buf):
        time = struct.unpack_from(">H", buf, offset=0)[0]
        time &= ~NEXT_DAY_FLAG
        return time

    @staticmethod
    def _parse_time(string):
        parts = string.split(":")
        if len(parts) != 2:
            raise ValueError("Time must contain ':' separator")

        hours = int(parts[0])
        minutes = int(parts[1])

        return hours * 60 + minutes

    @staticmethod
    def _read_temp_from_buf(buf):
        return struct.unpack_from(">H", buf, offset=4)[0] / 100

    @staticmethod
    def _parse_temp(string):
        return float(string)

    @staticmethod
    def _validate_time(time):
        if time < 0:
            raise ValueError("Time must be between 00:00 and 23:59")
        if time >= 24 * 60:
            raise ValueError("Time must be between 00:00 and 23:59")

    @staticmethod
    def _validate_temp(temp):
        if temp < 5:
            raise ValueError("Temperature must be between 5 and 30 °C")
        if temp > 30:
            raise ValueError("Temperature must be between 5 and 30 °C")
        if (temp * 10) % 5 != 0:
            raise ValueError("Temperature must be whole or half degrees")

    def _write_time_to_buf(self, buf):
        time = self._time
        if self._is_next_day:
            time |= NEXT_DAY_FLAG
        struct.pack_into(">H", buf, 0, time)

    def _write_temp_to_buf(self, buf):
        struct.pack_into(">H", buf, 4, int(self._temp * 100))

    def is_next_day(self):
        """Return if event is on the next day."""
        return self._is_next_day

    def set_next_day(self, is_next_day):
        """Set if event is on the next day."""
        self._is_next_day = is_next_day

    def get_time(self):
        """Return event time."""
        return self._time

    def __str__(self):
        """Return event as string."""
        return f"{math.floor(self._time / 60)}:{f'{self._time % 60:0>2}'},{f'{self._temp:.1f}'}"

    def serialize(self):
        """Serialize event to bytes."""
        result = bytearray(6)
        self._write_time_to_buf(result)
        self._write_temp_to_buf(result)
        return result


class ScheduleSettings(t.LVBytes):
    """Schedule settings object."""

    def __new__(cls, value):
        """Create ScheduleSettings object from bytes or string."""
        day_selection = None
        events: list[ScheduleEvent] = []
        if isinstance(value, bytes):
            ScheduleSettings._verify_buffer_len(value)
            ScheduleSettings._verify_magic_byte(value)
            day_selection = ScheduleSettings._read_day_selection(value)
            events = [ScheduleSettings._read_event(value, i) for i in range(4)]
        elif isinstance(value, str):
            groups = value.split("|")
            ScheduleSettings._verify_string(groups)
            day_selection = ScheduleSettings._read_day_selection(groups[0])
            events = [ScheduleSettings._read_event(groups[i + 1], i) for i in range(4)]
        else:
            raise TypeError(
                f"Cannot create ScheduleSettings object from type: {type(value)}"
            )

        for i in range(1, 4):
            if events[i].get_time() < events[i - 1].get_time():
                events[i].set_next_day(True)
        ScheduleSettings._verify_event_durations(events)

        result = bytearray(b"\x04")
        result.append(ScheduleSettings._get_day_selection_byte(day_selection))
        for e in events:
            result.extend(e.serialize())
        return super().__new__(cls, bytes(result))

    @staticmethod
    def _verify_buffer_len(buf):
        if len(buf) != 26:
            raise ValueError("Buffer size must equal 26")

    @staticmethod
    def _verify_magic_byte(buf):
        if struct.unpack_from("c", buf, offset=0)[0][0] != 0x04:
            raise ValueError("Magic byte must be equal to 0x04")

    @staticmethod
    def _verify_string(groups):
        if len(groups) != 5:
            raise ValueError("There must be 5 groups in a string")
        days = groups[0].split(",")
        ScheduleSettings._verify_day_selection_in_str(days)

    @staticmethod
    def _verify_day_selection_in_str(days):
        if len(days) == 0 or len(days) > 7:
            raise ValueError("Number of days selected must be between 1 and 7")
        if len(days) != len(set(days)):
            raise ValueError("Duplicate day names present")
        for d in days:
            if d not in DAYS_MAP:
                raise ValueError(
                    f"String: {d} is not a valid day name, valid names: mon, tue, wed, thu, fri, sat, sun"
                )

    @staticmethod
    def _read_day_selection(value):
        day_selection = []
        if isinstance(value, bytes):
            byte = struct.unpack_from("c", value, offset=1)[0][0]
            if byte & 0x01:
                raise ValueError("Incorrect day selected")
            for i, v in DAYS_MAP.items():
                if byte & v:
                    day_selection.append(i)
            ScheduleSettings._verify_day_selection_in_str(day_selection)
        elif isinstance(value, str):
            day_selection = value.split(",")
            ScheduleSettings._verify_day_selection_in_str(day_selection)
        return day_selection

    @staticmethod
    def _read_event(value, index):
        if isinstance(value, bytes):
            event_buf = value[2 + index * 6 : 8 + index * 6]
            return ScheduleEvent(event_buf)
        return ScheduleEvent(value)

    @staticmethod
    def _verify_event_durations(events):
        full_day = 24 * 60
        prev_time = events[0].get_time()
        durations = []
        for i in range(1, 4):
            event = events[i]
            if event.is_next_day():
                durations.append(full_day - prev_time + event.get_time())
            else:
                durations.append(event.get_time() - prev_time)
            prev_time = event.get_time()
        if any(d < 60 for d in durations):
            raise ValueError("The individual times must be at least 1 hour apart")
        if sum(durations) > full_day:
            raise ValueError("The start and end times must be at most 24 hours apart")

    @staticmethod
    def _get_day_selection_byte(day_selection):
        byte = 0x00
        for d in day_selection:
            byte |= DAYS_MAP[d]
        return byte

    def __str__(self):
        """Return ScheduleSettings as string."""
        day_selection = ScheduleSettings._read_day_selection(self)
        events = [ScheduleSettings._read_event(self, i) for i in range(4)]
        result = ",".join(day_selection)
        for e in events:
            result += f"|{e}"
        return result


class LocalDeviceTemperatureCluster(LocalDataCluster, DeviceTemperature):
    """Device temperature cluster populated from the E1 TRV 0x00F7 heartbeat."""


class AqaraThermostatSpecificCluster(XiaomiAqaraE1Cluster):
    """Aqara manufacturer specific settings."""

    class AttributeDefs(XiaomiAqaraE1Cluster.AttributeDefs):
        """Attribute definitions."""

        firmware_version: Final = ZCLAttributeDef(
            id=FIRMWARE_VERSION,
            type=t.uint32_t,
            access="rp",
            manufacturer_code=XIAOMI_MANUFACTURER_CODE,
        )
        aqara_heartbeat: Final = ZCLAttributeDef(
            id=XIAOMI_AQARA_ATTRIBUTE_E1,
            type=t.LVBytes,
            access="rp",
            manufacturer_code=XIAOMI_MANUFACTURER_CODE,
        )
        calibrate: Final = ZCLAttributeDef(
            id=CALIBRATE,
            type=t.uint8_t,
            access="w",
            manufacturer_code=XIAOMI_MANUFACTURER_CODE,
        )
        system_mode: Final = ZCLAttributeDef(
            id=SYSTEM_MODE,
            type=t.uint8_t,
            manufacturer_code=XIAOMI_MANUFACTURER_CODE,
        )
        preset: Final = ZCLAttributeDef(
            id=PRESET,
            type=t.uint8_t,
            manufacturer_code=XIAOMI_MANUFACTURER_CODE,
        )
        window_detection: Final = ZCLAttributeDef(
            id=WINDOW_DETECTION,
            type=t.uint8_t,
            manufacturer_code=XIAOMI_MANUFACTURER_CODE,
        )
        valve_detection: Final = ZCLAttributeDef(
            id=VALVE_DETECTION,
            type=t.uint8_t,
            manufacturer_code=XIAOMI_MANUFACTURER_CODE,
        )
        valve_alarm: Final = ZCLAttributeDef(
            id=VALVE_ALARM,
            type=t.uint32_t,
            access="rp",
            manufacturer_code=XIAOMI_MANUFACTURER_CODE,
        )
        schedule_settings: Final = ZCLAttributeDef(
            id=SCHEDULE_SETTINGS,
            type=ScheduleSettings,
            manufacturer_code=XIAOMI_MANUFACTURER_CODE,
        )
        child_lock: Final = ZCLAttributeDef(
            id=CHILD_LOCK,
            type=t.uint8_t,
            manufacturer_code=XIAOMI_MANUFACTURER_CODE,
        )
        away_preset_temperature: Final = ZCLAttributeDef(
            id=AWAY_PRESET_TEMPERATURE,
            type=t.uint32_t,
            manufacturer_code=XIAOMI_MANUFACTURER_CODE,
        )
        window_open: Final = ZCLAttributeDef(
            id=WINDOW_OPEN,
            type=t.uint8_t,
            access="rp",
            manufacturer_code=XIAOMI_MANUFACTURER_CODE,
        )
        calibrated: Final = ZCLAttributeDef(
            id=CALIBRATED,
            type=t.uint8_t,
            access="rp",
            manufacturer_code=XIAOMI_MANUFACTURER_CODE,
        )
        schedule: Final = ZCLAttributeDef(
            id=SCHEDULE,
            type=t.uint8_t,
            manufacturer_code=XIAOMI_MANUFACTURER_CODE,
        )
        sensor: Final = ZCLAttributeDef(
            id=SENSOR,
            type=t.uint8_t,
            manufacturer_code=XIAOMI_MANUFACTURER_CODE,
        )
        battery_percentage: Final = ZCLAttributeDef(
            id=BATTERY_PERCENTAGE,
            type=t.uint8_t,
            access="rp",
            manufacturer_code=XIAOMI_MANUFACTURER_CODE,
        )
        # Local centidegree (0.01 °C) attribute translated to 0xFFF2 temperature frames.
        # manufacturer_code must match the cluster's effective code (0x115F) so zigpy
        # reloads persisted values from zigbee.db on restart.
        external_temperature: Final = ZCLAttributeDef(
            id=EXTERNAL_TEMPERATURE,
            type=t.int16s,
            access="rw",
            manufacturer_code=XIAOMI_MANUFACTURER_CODE,
        )
        sensor_link: Final = ZCLAttributeDef(
            id=SENSOR_LINK,
            type=t.LVBytes,
            access="w",
            manufacturer_code=XIAOMI_MANUFACTURER_CODE,
        )
        setup: Final = ZCLAttributeDef(
            id=LOCAL_SETUP_MODE,
            type=t.Bool,
            access="r",
            manufacturer_code=XIAOMI_MANUFACTURER_CODE,
        )
        power_outage_count: Final = ZCLAttributeDef(
            id=LOCAL_POWER_OUTAGE_COUNT,
            type=t.uint16_t,
            access="r",
            manufacturer_code=XIAOMI_MANUFACTURER_CODE,
        )

    LOCAL_ATTRIBUTES: Final[frozenset[int]] = frozenset(
        {
            LOCAL_SETUP_MODE,
            LOCAL_POWER_OUTAGE_COUNT,
            EXTERNAL_TEMPERATURE,
        }
    )

    def _parse_aqara_attributes(self, value: bytes) -> dict[str, Any]:
        """Parse E1 TRV 0x00F7 heartbeat TLV payload using the shared Xiaomi parser."""
        attributes = super()._parse_aqara_attributes(value)

        # Tag 3 (device temperature) is already mapped to TEMPERATURE by the base parser
        # and dispatched to endpoint.device_temperature. Map tag 105 so the base handler
        # dispatches battery percentage to endpoint.power.
        if (battery := attributes.pop("0xff01-105", None)) is not None:
            attributes[BATTERY_PERCENTAGE_REMAINING_ATTRIBUTE] = battery

        return attributes

    def _handle_attribute_event(
        self,
        event: AttributeReportedEvent | AttributeUpdatedEvent | AttributeReadEvent,
    ) -> None:
        """Dispatch E1 TRV-specific 0x00F7 heartbeat fields after shared Xiaomi handling."""
        super()._handle_attribute_event(event)
        if event.attribute_id != XIAOMI_AQARA_ATTRIBUTE_E1:
            return

        attributes = self._parse_aqara_attributes(event.value)

        # Tag 5 counts boots (1 after first power-on); match Z2M's power_outage_count.
        if (outage_count := attributes.get(XIAOMI_ATTR_5)) is not None:
            self.update_attribute(
                LOCAL_POWER_OUTAGE_COUNT, max(int(outage_count) - 1, 0)
            )

        if (fw_version := attributes.get("0xff01-13")) is not None:
            self.update_attribute(FIRMWARE_VERSION, fw_version)

        if (preset := attributes.get("0xff01-101")) is not None:
            self.update_attribute(PRESET, preset)

        if (local_temp := attributes.get("0xff01-102")) is not None:
            self.endpoint.thermostat.update_attribute(
                Thermostat.AttributeDefs.local_temperature.id, local_temp
            )

        if (valve_alarm := attributes.get("0xff01-104")) is not None:
            self.update_attribute(VALVE_ALARM, valve_alarm)

    @staticmethod
    def _build_sensor_mode_frames(
        is_external: bool, ieee: t.EUI64, timestamp: int
    ) -> tuple[bytes, bytes]:
        """Build the pair of 0xFFF2 frames to switch between internal and external sensor."""
        device_ieee = bytes(reversed(ieee))
        ts_bytes = struct.pack(">I", timestamp)

        if is_external:
            params1 = (
                ts_bytes
                + bytes([0x3D, 0x04])
                + device_ieee
                + EXTERNAL_SENSOR_IEEE
                + LINK_TAIL_1
            )
            params2 = (
                ts_bytes
                + bytes([0x3D, 0x05])
                + device_ieee
                + EXTERNAL_SENSOR_IEEE
                + LINK_TAIL_2
            )
            action = FRAME_ACTION_LINK
        else:
            params1 = ts_bytes + bytes([0x3D, 0x05]) + device_ieee + UNLINK_TAIL
            params2 = ts_bytes + bytes([0x3D, 0x04]) + device_ieee + UNLINK_TAIL
            action = FRAME_ACTION_UNLINK

        return (
            build_aqara_frame(FRAME_COUNTER_PRIMARY, action, params1),
            build_aqara_frame(FRAME_COUNTER_SECONDARY, action, params2),
        )

    @staticmethod
    def _build_external_temp_frame(temp_centidegrees: int) -> bytes:
        """Build the 0xFFF2 frame sending an external temperature in centidegrees."""
        temp_buf = struct.pack(">f", float(temp_centidegrees))
        params = EXTERNAL_SENSOR_IEEE + SENSOR_TEMP_CHANNEL_SUFFIX + temp_buf
        return build_aqara_frame(FRAME_COUNTER_PRIMARY, FRAME_ACTION_SET_TEMP, params)

    async def read_attributes(
        self,
        attributes: list[int | str | foundation.ZCLAttributeDef],
        allow_cache: bool = False,
        only_cache: bool = False,
        manufacturer: int | UndefinedType | None = UNDEFINED,
        **kwargs,
    ) -> Any:
        """Answer local-only attributes from cache without marking them unsupported."""
        success: dict[int | str | foundation.ZCLAttributeDef, Any] = {}
        failure: dict[int | str | foundation.ZCLAttributeDef, foundation.Status] = {}
        remaining: list[int | str | foundation.ZCLAttributeDef] = []
        local_defs: set[foundation.ZCLAttributeDef] = set()

        for attr in attributes:
            try:
                attr_def = self.find_attribute(attr, manufacturer_code=manufacturer)
            except KeyError:
                remaining.append(attr)
                continue

            if attr_def.id not in self.LOCAL_ATTRIBUTES:
                remaining.append(attr)
                continue

            if attr_def in local_defs:
                raise ValueError(
                    f"Cannot read the same attribute twice in the same call: {attr_def}"
                )

            local_defs.add(attr_def)
            if (value := self.get(attr_def.id)) is not None:
                success[attr] = attr_def.type(value)

        if remaining:
            remote_success, remote_failure = await super().read_attributes(
                remaining,
                allow_cache=allow_cache,
                only_cache=only_cache,
                manufacturer=manufacturer,
                **kwargs,
            )
            success.update(remote_success)
            failure.update(remote_failure)

        return success, failure

    def is_attribute_unsupported(
        self, attr: int | str | foundation.ZCLAttributeDef
    ) -> bool:
        """Report local quirk-defined attributes as supported."""
        try:
            if self.find_attribute(attr).id in self.LOCAL_ATTRIBUTES:
                return False
        except KeyError:
            pass
        return super().is_attribute_unsupported(attr)

    async def write_attributes(
        self,
        attributes: dict[str | int | foundation.ZCLAttributeDef, Any],
        **kwargs,
    ) -> list[list[foundation.WriteAttributesStatusRecord]]:
        """Translate sensor mode and external temperature writes into 0xFFF2 frames."""
        result: list[list[foundation.WriteAttributesStatusRecord]] = []
        remaining: dict[str | int | foundation.ZCLAttributeDef, Any] = {}
        update_cache = kwargs.pop("update_cache", True)

        for attr, value in attributes.items():
            try:
                attr_def = self.find_attribute(attr)
            except KeyError:
                remaining[attr] = value
                continue

            if attr_def.id == SENSOR:
                is_external = bool(int(value))
                frame1, frame2 = self._build_sensor_mode_frames(
                    is_external, self.endpoint.device.ieee, int(time.time())
                )
                res1 = await super().write_attributes(
                    {SENSOR_LINK: frame1}, update_cache=False, **kwargs
                )
                if not _write_succeeded(res1):
                    result += res1
                    continue
                res2 = await super().write_attributes(
                    {SENSOR_LINK: frame2}, update_cache=False, **kwargs
                )
                result += res2
                if update_cache and _write_succeeded(res2):
                    mode = SensorMode.External if is_external else SensorMode.Internal
                    self._update_attribute(SENSOR, mode)
                    if (
                        is_external
                        and (cached_temp := self.get(EXTERNAL_TEMPERATURE)) is not None
                    ):
                        temp_frame = self._build_external_temp_frame(int(cached_temp))
                        await super().write_attributes(
                            {SENSOR_LINK: temp_frame}, update_cache=False, **kwargs
                        )
            elif attr_def.id == EXTERNAL_TEMPERATURE:
                clamped = max(
                    MIN_EXTERNAL_TEMP_CENTIDEGREES,
                    min(MAX_EXTERNAL_TEMP_CENTIDEGREES, round(float(value))),
                )
                if self.get(SENSOR) == SensorMode.Internal:
                    # Cache locally while in internal sensor mode; pushed automatically
                    # when switching back to External (matching Z2M behavior).
                    if update_cache:
                        self._update_attribute(EXTERNAL_TEMPERATURE, clamped)
                    result.append(
                        [
                            foundation.WriteAttributesStatusRecord(
                                status=foundation.Status.SUCCESS,
                                attrid=EXTERNAL_TEMPERATURE,
                            )
                        ]
                    )
                    continue
                frame = self._build_external_temp_frame(clamped)
                res = await super().write_attributes(
                    {SENSOR_LINK: frame}, update_cache=False, **kwargs
                )
                result += res
                if update_cache and _write_succeeded(res):
                    self._update_attribute(EXTERNAL_TEMPERATURE, clamped)
            else:
                remaining[attr] = value

        if remaining:
            result += await super().write_attributes(
                remaining, update_cache=update_cache, **kwargs
            )
        return result

    def _update_attribute(self, attrid, value):
        self.debug("Updating attribute on Xiaomi cluster %s with %s", attrid, value)
        if attrid == BATTERY_PERCENTAGE:
            self.endpoint.power.battery_percent_reported(value)
        elif attrid == SYSTEM_MODE:
            # update ZCL system_mode attribute (e.g. on attribute reports)
            self.endpoint.thermostat.update_attribute(
                ZCL_SYSTEM_MODE, XIAOMI_SYSTEM_MODE_MAP[value]
            )
        elif attrid == PRESET:
            is_setup = value == SETUP_MODE_PRESET
            super()._update_attribute(LOCAL_SETUP_MODE, is_setup)
            if is_setup:
                return
        elif attrid == SENSOR:
            # Device reports 0=internal, 1 or 2=external
            value = SensorMode.External if value else SensorMode.Internal
        super()._update_attribute(attrid, value)
        if attrid == FIRMWARE_VERSION and Ota.cluster_id in self.endpoint.out_clusters:
            self.endpoint.out_clusters[Ota.cluster_id].update_attribute(
                Ota.AttributeDefs.current_file_version.id, value
            )


class XiaomiE1OtaCluster(CustomCluster, Ota):
    """OTA cluster that corrects the wrong firmware version reported by the E1 TRV.

    The thermostat reports a low, incorrect ``current_file_version`` in both the OTA
    attribute (0x0002) and its ``query_next_image`` command, so the device looks
    permanently out of date and the update entity is stuck on "update available" even
    right after a successful update. The real, OTA-comparable version is reported on
    the Aqara manufacturer cluster (attribute 0x00EE); substitute it on all paths.

    This mirrors the ``lumiFileVersion`` override Zigbee2MQTT applies to this model.
    """

    _last_query_cmd: QueryNextImageCommand | None = None

    def _correct_file_version(self) -> int | None:
        """Return the real firmware version from the Aqara cluster, if known."""
        return self.endpoint.opple_cluster.get(FIRMWARE_VERSION)

    @property
    def last_query_cmd(self) -> QueryNextImageCommand | None:
        """Return the last OTA query command with the corrected file version."""
        cmd = self._last_query_cmd
        if (
            cmd is not None
            and (real_version := self._correct_file_version()) is not None
        ):
            return cmd.replace(current_file_version=real_version)
        return cmd

    @last_query_cmd.setter
    def last_query_cmd(self, value: QueryNextImageCommand | None) -> None:
        """Store the last OTA query command, correcting the file version if known."""
        if (
            value is not None
            and (real_version := self._correct_file_version()) is not None
        ):
            value = value.replace(current_file_version=real_version)
        self._last_query_cmd = value

    def get(self, key: int | str | foundation.ZCLAttributeDef, default: Any = None):
        """Return the corrected ``current_file_version`` when known."""
        if (
            key
            in (
                Ota.AttributeDefs.current_file_version.id,
                Ota.AttributeDefs.current_file_version.name,
                Ota.AttributeDefs.current_file_version,
            )
            and (real_version := self._correct_file_version()) is not None
        ):
            return real_version
        return super().get(key, default)

    def _update_attribute(self, attrid, value):
        """Override the device's wrong ``current_file_version`` attribute value."""
        if (
            attrid == Ota.AttributeDefs.current_file_version.id
            and (real_version := self._correct_file_version()) is not None
        ):
            value = real_version
        super()._update_attribute(attrid, value)

    def handle_cluster_request(self, hdr, args, *, dst_addressing=None):
        """Override the wrong ``current_file_version`` in ``query_next_image``.

        zigpy caches this command as ``last_query_cmd`` and uses its
        ``current_file_version`` directly to decide whether an image is available, so
        the value must be corrected before delegating to the base handler.
        """
        if (
            hdr.command_id == self.ServerCommandDefs.query_next_image.id
            and (real_version := self._correct_file_version()) is not None
        ):
            args = args.replace(current_file_version=real_version)
        super().handle_cluster_request(hdr, args, dst_addressing=dst_addressing)


class AqaraThermostat(ZhaThermostat):
    """ZHA Thermostat entity exposing Aqara E1 presets natively on climate."""

    _server_cluster_config = {
        **ZhaThermostat._server_cluster_config,
        AqaraThermostatSpecificCluster.cluster_id: ClusterConfig(
            attributes={
                AqaraThermostatSpecificCluster.AttributeDefs.preset: AttrConfig(
                    read_on_startup=True
                ),
                AqaraThermostatSpecificCluster.AttributeDefs.away_preset_temperature: AttrConfig(
                    read_on_startup=True
                ),
            }
        ),
    }

    def __init__(self, endpoint, device, **kwargs) -> None:
        """Initialize Aqara E1 thermostat entity."""
        self._opple_cluster = endpoint.zigpy_endpoint.in_clusters[
            AqaraThermostatSpecificCluster.cluster_id
        ]
        super().__init__(endpoint=endpoint, device=device, **kwargs)

    def recompute_capabilities(self) -> None:
        """Expose Aqara E1 preset modes on the climate entity."""
        super().recompute_capabilities()
        self._presets = [
            ClimatePreset.NONE,
            ClimatePreset.AWAY,
            ClimatePreset.SCHEDULE,
        ]
        self._supported_features |= ClimateEntityFeature.PRESET_MODE

    def on_add(self) -> None:
        """Subscribe to Aqara manufacturer cluster preset/away-temp updates."""
        super().on_add()
        for event_type in (
            AttributeReadEvent,
            AttributeReportedEvent,
            AttributeUpdatedEvent,
            AttributeWrittenEvent,
        ):
            self._on_remove_callbacks.append(
                self._opple_cluster.on_event(
                    event_type.event_type, self._handle_opple_attribute_updated
                )
            )

    def _handle_opple_attribute_updated(
        self,
        event: AttributeReadEvent
        | AttributeReportedEvent
        | AttributeUpdatedEvent
        | AttributeWrittenEvent,
    ) -> None:
        """Refresh climate state when preset or away temperature changes."""
        if event.attribute_id in (PRESET, AWAY_PRESET_TEMPERATURE):
            self.maybe_emit_state_changed_event()

    @property
    def preset_mode(self) -> str:
        """Return the current preset mode from the Aqara manufacturer cluster."""
        raw = self._opple_cluster.get(PRESET)
        if raw is None:
            return ClimatePreset.NONE
        return AQARA_PRESET_TO_CLIMATE.get(int(raw), ClimatePreset.NONE)

    @property
    def target_temperature(self) -> float | None:
        """Return away_preset_temperature while in Away preset, else heating setpoint."""
        if self.hvac_mode == HVACMode.HEAT and self.preset_mode == ClimatePreset.AWAY:
            away_temp = self._opple_cluster.get(AWAY_PRESET_TEMPERATURE)
            if away_temp is not None:
                return round(away_temp / ZCL_TEMP, 1)
            return (
                round(self._occupied_heating_setpoint / ZCL_TEMP, 1)
                if self._occupied_heating_setpoint is not None
                else None
            )
        return super().target_temperature

    async def async_set_preset_mode(self, preset_mode: str) -> None:
        """Set Aqara E1 TRV preset mode directly via 0xFCC0 attribute 0x0272."""
        aqara_preset = CLIMATE_PRESET_TO_AQARA.get(preset_mode)
        if aqara_preset is None:
            self.debug("Preset mode '%s' is not supported", preset_mode)
            return
        await write_attributes_safe(
            self._opple_cluster,
            {AqaraThermostatSpecificCluster.AttributeDefs.preset.name: aqara_preset},
        )
        self.maybe_emit_state_changed_event()

    async def _async_set_heating_setpoint(
        self, temperature: int, is_away: bool
    ) -> None:
        """Write away_preset_temperature when in Away preset, else occupied setpoint."""
        if is_away:
            await write_attributes_safe(
                self._opple_cluster,
                {
                    AqaraThermostatSpecificCluster.AttributeDefs.away_preset_temperature.name: temperature
                },
            )
            return
        await super()._async_set_heating_setpoint(temperature, is_away=False)


(
    QuirkBuilder(LUMI, "lumi.airrtc.agl001")
    .replaces(ThermostatCluster)
    .replaces(XiaomiPowerConfiguration)
    .replaces(AqaraThermostatSpecificCluster)
    .replaces(XiaomiE1OtaCluster, cluster_type=ClusterType.Client)
    .adds(LocalDeviceTemperatureCluster)
    .replaces_entity(
        ZhaThermostat,
        AqaraThermostat,
        endpoint_id=1,
        cluster_id=ThermostatCluster.cluster_id,
    )
    # Remove legacy ZHA-hardcoded entities for this model so the v2 entities below
    # take over their exact unique IDs without creating duplicates, and remove
    # default Thermostat sensors whose underlying attributes this TRV never reports.
    .removes_entity(
        EntityFilter(entity_cls=AqaraThermostatChildLock),
        EntityFilter(entity_cls=AqaraThermostatWindowDetection),
        EntityFilter(entity_cls=AqaraThermostatValveDetection),
        EntityFilter(entity_cls=AqaraThermostatWindowOpen),
        EntityFilter(entity_cls=AqaraThermostatValveAlarm),
        EntityFilter(entity_cls=AqaraThermostatCalibrated),
        EntityFilter(entity_cls=AqaraThermostatExternalSensor),
        EntityFilter(entity_cls=AqaraThermostatPreset),
        EntityFilter(entity_cls=AqaraThermostatAwayTemp),
        EntityFilter(entity_cls=ThermostatHVACAction),
        EntityFilter(entity_cls=SetpointChangeSourceTimestamp),
    )
    .switch(
        attribute_name=AqaraThermostatSpecificCluster.AttributeDefs.child_lock.name,
        cluster_id=AqaraThermostatSpecificCluster.cluster_id,
        unique_id_suffix=f"{AqaraThermostatSpecificCluster.cluster_id}-child_lock",
        translation_key="child_lock",
        fallback_name="Child lock",
    )
    .switch(
        attribute_name=AqaraThermostatSpecificCluster.AttributeDefs.window_detection.name,
        cluster_id=AqaraThermostatSpecificCluster.cluster_id,
        unique_id_suffix=f"{AqaraThermostatSpecificCluster.cluster_id}-window_detection",
        translation_key="window_detection",
        fallback_name="Open window detection",
    )
    .switch(
        attribute_name=AqaraThermostatSpecificCluster.AttributeDefs.valve_detection.name,
        cluster_id=AqaraThermostatSpecificCluster.cluster_id,
        unique_id_suffix=f"{AqaraThermostatSpecificCluster.cluster_id}-valve_detection",
        translation_key="valve_detection",
        fallback_name="Valve detection",
    )
    .switch(
        attribute_name=AqaraThermostatSpecificCluster.AttributeDefs.schedule.name,
        cluster_id=AqaraThermostatSpecificCluster.cluster_id,
        translation_key="schedule",
        fallback_name="Schedule",
    )
    .binary_sensor(
        attribute_name=AqaraThermostatSpecificCluster.AttributeDefs.valve_alarm.name,
        cluster_id=AqaraThermostatSpecificCluster.cluster_id,
        device_class=BinarySensorDeviceClass.PROBLEM,
        attribute_converter=bool,
        unique_id_suffix=f"{AqaraThermostatSpecificCluster.cluster_id}-valve_alarm",
        translation_key="valve_alarm",
        fallback_name="Valve alarm",
    )
    .binary_sensor(
        attribute_name=AqaraThermostatSpecificCluster.AttributeDefs.window_open.name,
        cluster_id=AqaraThermostatSpecificCluster.cluster_id,
        device_class=BinarySensorDeviceClass.WINDOW,
        unique_id_suffix=f"{AqaraThermostatSpecificCluster.cluster_id}-window_open",
        translation_key="window_open",
        fallback_name="Window open",
    )
    .binary_sensor(
        attribute_name=AqaraThermostatSpecificCluster.AttributeDefs.calibrated.name,
        cluster_id=AqaraThermostatSpecificCluster.cluster_id,
        entity_type=EntityType.DIAGNOSTIC,
        unique_id_suffix=f"{AqaraThermostatSpecificCluster.cluster_id}-calibrated",
        translation_key="calibrated",
        fallback_name="Calibrated",
    )
    .binary_sensor(
        attribute_name=AqaraThermostatSpecificCluster.AttributeDefs.setup.name,
        cluster_id=AqaraThermostatSpecificCluster.cluster_id,
        entity_type=EntityType.DIAGNOSTIC,
        translation_key="setup_mode",
        fallback_name="Setup mode",
    )
    .sensor(
        attribute_name=AqaraThermostatSpecificCluster.AttributeDefs.power_outage_count.name,
        cluster_id=AqaraThermostatSpecificCluster.cluster_id,
        state_class=SensorStateClass.TOTAL_INCREASING,
        entity_type=EntityType.DIAGNOSTIC,
        translation_key="power_outage_count",
        fallback_name="Power outage count",
    )
    .enum(
        attribute_name=AqaraThermostatSpecificCluster.AttributeDefs.sensor.name,
        enum_class=SensorMode,
        cluster_id=AqaraThermostatSpecificCluster.cluster_id,
        unique_id_suffix=f"{AqaraThermostatSpecificCluster.cluster_id}-sensor",
        translation_key="sensor_mode",
        fallback_name="Sensor mode",
    )
    .number(
        attribute_name=AqaraThermostatSpecificCluster.AttributeDefs.away_preset_temperature.name,
        cluster_id=AqaraThermostatSpecificCluster.cluster_id,
        min_value=5,
        max_value=30,
        step=0.5,
        unit=UnitOfTemperature.CELSIUS,
        multiplier=0.01,
        device_class=NumberDeviceClass.TEMPERATURE,
        unique_id_suffix=f"{AqaraThermostatSpecificCluster.cluster_id}-away_preset_temperature",
        translation_key="away_preset_temperature",
        fallback_name="Away preset temperature",
    )
    .number(
        attribute_name=AqaraThermostatSpecificCluster.AttributeDefs.external_temperature.name,
        cluster_id=AqaraThermostatSpecificCluster.cluster_id,
        min_value=0.0,
        max_value=55.0,
        step=0.1,
        unit=UnitOfTemperature.CELSIUS,
        multiplier=0.01,
        mode="box",
        device_class=NumberDeviceClass.TEMPERATURE,
        translation_key="external_temperature",
        fallback_name="External temperature",
    )
    .write_attr_button(
        attribute_name=AqaraThermostatSpecificCluster.AttributeDefs.calibrate.name,
        attribute_value=1,
        cluster_id=AqaraThermostatSpecificCluster.cluster_id,
        entity_type=EntityType.CONFIG,
        translation_key="calibrate_valve",
        fallback_name="Calibrate valve",
    )
    .add_to_registry()
)
