"""Configure this sensor process before rclpy.init; inspect once after DDS init.

Fast DDS XML alone is insufficient: rmw_fastrtps LOCALHOST discovery adds
SHM again. SYSTEM_DEFAULT avoids that override; the XML restricts UDP to
127.0.0.1. Other processes retain their existing discovery configuration.
Set STAGE12_SENSOR_TRANSPORT=builtin to retain the inherited environment.
"""

import os
from pathlib import Path


_PROFILE_PATH = Path(__file__).resolve().parents[1] / "config" / "sensor_udp_loopback.xml"
_PROC_MAPS_PATH = Path("/proc/self/maps")
_MAX_MAPS_BYTES = 1024 * 1024
_MAX_SHM_MAPPINGS = 16


def configure_sensor_transport(mode=None):
    """Set only this process's DDS discovery environment, before DDS creation.

    Return the selected mode and absolute profile path. Invalid modes, missing
    profiles and nonempty ROS_STATIC_PEERS fail before any environment change.
    Static peer configurations have not been verified with this loopback mode;
    leave them untouched and require an explicit builtin rollback instead.
    """
    if mode is None:mode = os.environ.get("STAGE12_SENSOR_TRANSPORT", "udp_loopback")
    if mode == "builtin":
        return {"mode": mode, "profile_path": None}
    if mode != "udp_loopback":
        raise ValueError("STAGE12_SENSOR_TRANSPORT must be udp_loopback or builtin")
    if os.environ.get("ROS_STATIC_PEERS", ""):
        raise ValueError("ROS_STATIC_PEERS is unverified with udp_loopback; use builtin or clear it explicitly")
    profile_path = _PROFILE_PATH.resolve()
    if not profile_path.is_file():
        raise FileNotFoundError(f"sensor UDP loopback profile is missing: {profile_path}")
    os.environ.update({
        "FASTRTPS_DEFAULT_PROFILES_FILE": str(profile_path),
        "ROS_LOCALHOST_ONLY": "0",
        "ROS_AUTOMATIC_DISCOVERY_RANGE": "SYSTEM_DEFAULT",
    })
    return {"mode": mode, "profile_path": str(profile_path)}


def inspect_sensor_transport(mode=None):
    """Return bounded, read-only evidence of this process's Fast DDS SHM maps.

    An empty list is only absence of mapping evidence in the captured prefix,
    not proof that DDS is initialized or every transport avoids SHM. Check
    maps_error and maps_truncated before interpreting an empty result.
    """
    result = {
        "mode": mode if mode is not None else os.environ.get("STAGE12_SENSOR_TRANSPORT", "udp_loopback"),
        "profile_path": os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE"),
        "fastrtps_shm_mappings": [],
        "maps_truncated": False,
        "maps_error": None,
    }
    try:
        with _PROC_MAPS_PATH.open("rb") as stream:
            captured = stream.read(_MAX_MAPS_BYTES + 1)
    except OSError as exc:
        result["maps_error"] = f"{type(exc).__name__}: {exc}"
        return result

    result["maps_truncated"] = len(captured) > _MAX_MAPS_BYTES
    captured = captured[:_MAX_MAPS_BYTES]
    # Ignore a partial trailing record rather than invent a mapping name.
    if result["maps_truncated"] and not captured.endswith(b"\n"):
        captured = captured.rpartition(b"\n")[0]
    mappings = result["fastrtps_shm_mappings"]
    for line in captured.decode("utf-8", errors="replace").splitlines():
        fields = line.split(None, 5)
        if len(fields) < 6 or not fields[5].startswith("/dev/shm/fastrtps_"):
            continue
        name = fields[5]
        if name in mappings:
            continue
        if len(mappings) >= _MAX_SHM_MAPPINGS:
            result["maps_truncated"] = True
            break
        mappings.append(name)
    return result
