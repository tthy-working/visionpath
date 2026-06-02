"""
VisionPath Bluetooth LE GATT server — runs on Raspberry Pi 5.

Requires: pip install bless
Run this module from Object_size_detection.py by importing
VisionPathBLE and calling its methods.

Service UUID  : 12345678-1234-1234-1234-123456789abc
Detection char: 12345678-1234-1234-1234-123456789abd  (notify + read)
Command char  : 12345678-1234-1234-1234-123456789abe  (write)
"""

import asyncio
import json
import logging
import threading
from typing import Any, Union

from bless import (
    BlessGATTCharacteristic,
    BlessServer,
    GATTAttributePermissions,
    GATTCharacteristicProperties,
)

logger = logging.getLogger(__name__)

SERVICE_UUID     = "12345678-1234-1234-1234-123456789abc"
DETECT_CHAR_UUID = "12345678-1234-1234-1234-123456789abd"
COMMAND_CHAR_UUID = "12345678-1234-1234-1234-123456789abe"


class VisionPathBLE:
    """Thread-safe BLE peripheral.  Call start() once, then send_frame() each cycle."""

    def __init__(self, on_command=None):
        """
        on_command: optional callable(command: str) invoked when the phone
                    sends START / STOP or a JSON config string.
        """
        self._on_command = on_command
        self._server: BlessServer | None = None
        self._loop: asyncio.AbstractEventLoop | None = None
        self._thread: threading.Thread | None = None
        self._ready = threading.Event()

    # ──────────────────────────── public API ────────────────────────────

    def start(self):
        """Spin up the BLE server in a background thread."""
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        self._ready.wait(timeout=15)

    def stop(self):
        if self._loop:
            asyncio.run_coroutine_threadsafe(self._shutdown(), self._loop)

    def send_frame(self, objects: list[dict], fps: float):
        """
        Notify the phone with current detection results.

        objects: list of dicts with keys id, label, conf, src ('y'/'g'), pos
        fps:     current frames-per-second
        """
        if self._server is None or self._loop is None:
            return
        payload = json.dumps({"fps": round(fps, 1), "objects": objects}).encode()
        asyncio.run_coroutine_threadsafe(
            self._notify(payload), self._loop
        )

    # ──────────────────────────── internals ────────────────────────────

    def _run(self):
        self._loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self._loop)
        self._loop.run_until_complete(self._serve())

    async def _serve(self):
        self._server = BlessServer(name="VisionPath", loop=self._loop)
        self._server.read_request_func = self._handle_read
        self._server.write_request_func = self._handle_write

        await self._server.add_gatt({
            SERVICE_UUID: {
                DETECT_CHAR_UUID: {
                    "Properties": (
                        GATTCharacteristicProperties.notify |
                        GATTCharacteristicProperties.read
                    ),
                    "Permissions": GATTAttributePermissions.readable,
                    "Value": b"{}",
                },
                COMMAND_CHAR_UUID: {
                    "Properties": GATTCharacteristicProperties.write,
                    "Permissions": GATTAttributePermissions.writeable,
                    "Value": None,
                },
            }
        })

        await self._server.start()
        logger.info("VisionPath BLE server advertising as 'VisionPath'")
        self._ready.set()

        # Keep the event loop alive
        while True:
            await asyncio.sleep(3600)

    async def _notify(self, payload: bytes):
        if self._server is None:
            return
        self._server.get_characteristic(DETECT_CHAR_UUID).value = payload
        await self._server.update_value(SERVICE_UUID, DETECT_CHAR_UUID)

    async def _shutdown(self):
        if self._server:
            await self._server.stop()

    def _handle_read(
        self, characteristic: BlessGATTCharacteristic, **kwargs
    ) -> bytearray:
        return bytearray(characteristic.value or b"{}")

    def _handle_write(
        self,
        characteristic: BlessGATTCharacteristic,
        value: Any,
        **kwargs,
    ):
        try:
            command = bytes(value).decode("utf-8").strip()
            logger.info("BLE command received: %s", command)
            if self._on_command:
                self._on_command(command)
        except Exception as e:
            logger.warning("Failed to parse BLE command: %s", e)


# ──────────────────────── integration helper ────────────────────────

def build_object_list(tracked: dict, gemini_results: list[dict]) -> list[dict]:
    """
    Convert the internal tracker dicts from Object_size_detection into the
    wire format expected by the phone app.

    tracked:       {id: {"label": str, "conf": float, "cx": int, "cy": int,
                         "fw": int, "fh": int, ...}}
    gemini_results: [{"label": str, "conf": float, "x1":…, "x2":…, "y1":…, "y2":…}]
    """
    objects = []

    for obj_id, info in tracked.items():
        label = info.get("label", "object")
        cx = info.get("cx", 0)
        fw = info.get("fw", 480)
        fh = info.get("fh", 360)
        cy = info.get("cy", fh // 2)

        if cx < fw * 0.33:
            pos = "left"
        elif cx > fw * 0.66:
            pos = "right"
        elif cy > fh * 0.7:
            pos = "close"
        else:
            pos = "ahead"

        objects.append({
            "id": obj_id,
            "label": label,
            "conf": round(float(info.get("conf", 0.0)), 2),
            "src": "y",
            "pos": pos,
        })

    for i, g in enumerate(gemini_results):
        x_mid = (g.get("x1", 0) + g.get("x2", 480)) / 2
        fw = 480
        pos = "left" if x_mid < fw * 0.33 else "right" if x_mid > fw * 0.66 else "ahead"
        objects.append({
            "id": 9000 + i,
            "label": g.get("label", "hazard"),
            "conf": round(float(g.get("conf", 0.85)), 2),
            "src": "g",
            "pos": pos,
        })

    # Phone shows max 5 — sort by confidence descending
    objects.sort(key=lambda o: o["conf"], reverse=True)
    return objects[:5]
