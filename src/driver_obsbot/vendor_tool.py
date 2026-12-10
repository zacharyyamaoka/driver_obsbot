"""D1's oracle: what the vendor's own tool says about the camera, parsed, and compared with what the driver reads.

The OBSBOT's vendor stack on Linux is uvcvideo, and its stock tool is ``v4l2-ctl`` (v4l-utils). The D1 rung: the
real driver's ``conf_table()`` equals ``v4l2-ctl -d <node> --list-ctrls`` on every control it knows (range, step,
default, current value, inactive flag). The oracle is the vendor tool's text, never this package's code: the parser
below only splits ``key=value`` pairs, and rows are matched by the control's V4L2 id (``0x00980900``), so a naming
difference (``white_balance_temperature`` vs this driver's ``white_balance_temperature_k``) cannot hide a row.

Pure functions; running ``v4l2-ctl`` is the caller's (tests/test_vendor_parity.py, gated on DRIVER_OBSBOT_REAL=1).
"""

from __future__ import annotations

import re
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any

from .v4l2 import CONTROL_IDS

_LINE = re.compile(r"^\s*(?P<name>\S+)\s+0x(?P<id>[0-9a-fA-F]{8})\s+\((?P<type>[^)]+)\)\s*:\s*(?P<rest>.*)$")
_PAIR = re.compile(r"(\w+)=(\S+)")
_NAME_BY_ID = {control_id: name for name, control_id in CONTROL_IDS.items()}


@dataclass(frozen=True)
class VendorControl:
    """One ``v4l2-ctl --list-ctrls`` row. Fields the tool does not print for that type are None (a bool has no
    min/max/step)."""

    vendor_name: str
    control_id: int
    control_type: str
    minimum: int | None
    maximum: int | None
    step: int | None
    default: int | None
    value: int | None
    inactive: bool


def parse_list_ctrls(text: str) -> dict[str, VendorControl]:
    """``v4l2-ctl --list-ctrls`` output -> {this driver's control name: row}, by V4L2 id. Rows for ids this driver
    does not know are kept under ``"0x<id>"`` so a comparison can name them."""

    rows: dict[str, VendorControl] = {}
    for line in text.splitlines():
        match = _LINE.match(line)
        if match is None:
            continue
        pairs = dict(_PAIR.findall(match["rest"]))

        def number(key: str) -> int | None:
            return int(pairs[key]) if key in pairs else None

        control_id = int(match["id"], 16)
        row = VendorControl(
            vendor_name=match["name"], control_id=control_id, control_type=match["type"].strip(),
            minimum=number("min"), maximum=number("max"), step=number("step"), default=number("default"),
            value=number("value"), inactive="inactive" in pairs.get("flags", "").split(","))
        rows[_NAME_BY_ID.get(control_id, f"0x{control_id:08x}")] = row
    return rows


def compare(vendor: Mapping[str, VendorControl], driver_table: Mapping[str, Mapping[str, Any]]) -> list[str]:
    """Every difference between the vendor tool's rows and the driver's ``conf_table()``, one sentence each; [] when
    they agree. A field the tool does not print is not compared."""

    differences = []
    for name in sorted(set(vendor) | set(driver_table)):
        if name not in driver_table:
            if name in CONTROL_IDS or not name.startswith("0x"):
                differences.append(f"{name}: v4l2-ctl lists it, the driver does not")
            continue
        if name not in vendor:
            differences.append(f"{name}: the driver reads it, v4l2-ctl does not list it")
            continue
        row, ours = vendor[name], driver_table[name]
        for field, key in (("minimum", "minimum"), ("maximum", "maximum"), ("step", "step"), ("default", "default"),
                           ("value", "value")):
            theirs = getattr(row, field)
            if theirs is not None and theirs != ours[key]:
                differences.append(f"{name}.{key}: v4l2-ctl {theirs}, driver {ours[key]}")
        if row.inactive != bool(ours["inactive"]):
            differences.append(f"{name}.inactive: v4l2-ctl {row.inactive}, driver {bool(ours['inactive'])}")
    return differences


__all__ = ["VendorControl", "compare", "parse_list_ctrls"]
