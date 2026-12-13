"""Aqara E1 Radiator Thermostat (lumi.airrtc.agl001 / SRTS-A01) Quirk."""

from __future__ import annotations

import math
import struct
from typing import Any, Final

from zha.application.platforms.binary_sensor import (
    AqaraThermostatCalibrated,
    AqaraThermostatExternalSensor,
    AqaraThermostatValveAlarm,
    AqaraThermostatWindowOpen,
)
from zha.application.platforms.number import AqaraThermostatAwayTemp
from zha.application.platforms.select import AqaraThermostatPreset
from zha.application.platforms.switch import (
    AqaraThermostatChildLock,
    AqaraThermostatValveDetection,
    AqaraThermostatWindowDetection,
)
import zigpy.types as t
from zigpy.zcl import ClusterType, foundation
from zigpy.zcl.clusters.general import Ota, QueryNextImageCommand
from zigpy.zcl.clusters.hvac import Thermostat
from zigpy.zcl.foundation import ZCLAttributeDef

from zhaquirks.builder import (
    BinarySensorDeviceClass,
    EntityFilter,
    EntityType,
    NumberDeviceClass,
    QuirkBuilder,
    UnitOfTemperature,
)
from zhaquirks.clusters import CustomCluster
from zhaquirks.xiaomi import LUMI, XiaomiAqaraE1Cluster, XiaomiPowerConfiguration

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

    def _update_attribute(self, attrid, value):
        self.debug("Updating attribute on Xiaomi cluster %s with %s", attrid, value)
        if attrid == BATTERY_PERCENTAGE:
            self.endpoint.power.battery_percent_reported(value)
        elif attrid == SYSTEM_MODE:
            # update ZCL system_mode attribute (e.g. on attribute reports)
            self.endpoint.thermostat.update_attribute(
                ZCL_SYSTEM_MODE, XIAOMI_SYSTEM_MODE_MAP[value]
            )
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


(
    QuirkBuilder(LUMI, "lumi.airrtc.agl001")
    .replaces(ThermostatCluster)
    .replaces(XiaomiPowerConfiguration)
    .replaces(AqaraThermostatSpecificCluster)
    .replaces(XiaomiE1OtaCluster, cluster_type=ClusterType.Client)
    # Remove legacy ZHA-hardcoded entities for this model so the v2 entities below
    # take over their exact unique IDs without creating duplicates. Once
    # zigpy/zha#621 removes these legacy classes from ZHA, drop these filters.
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
        attribute_name=AqaraThermostatSpecificCluster.AttributeDefs.sensor.name,
        cluster_id=AqaraThermostatSpecificCluster.cluster_id,
        entity_type=EntityType.DIAGNOSTIC,
        attribute_converter=bool,
        unique_id_suffix=f"{AqaraThermostatSpecificCluster.cluster_id}-sensor",
        translation_key="external_sensor",
        fallback_name="External sensor",
    )
    .enum(
        attribute_name=AqaraThermostatSpecificCluster.AttributeDefs.preset.name,
        enum_class=Preset,
        cluster_id=AqaraThermostatSpecificCluster.cluster_id,
        unique_id_suffix=f"{AqaraThermostatSpecificCluster.cluster_id}-preset",
        translation_key="preset",
        fallback_name="Preset",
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
    .add_to_registry()
)
