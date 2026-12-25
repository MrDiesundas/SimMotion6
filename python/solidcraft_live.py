"""Minimal MCP stdio client for the running SolidCraft desktop app (solidcraft-cli mcp --connect)."""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys


def find_cli() -> str:
    """solidcraft-cli from PATH, else from the default SolidCraft install folder."""
    found = shutil.which("solidcraft-cli")
    if found:
        return found
    for base in (os.environ.get("ProgramFiles"), os.environ.get("LOCALAPPDATA") and
                 os.path.join(os.environ["LOCALAPPDATA"], "Programs")):
        if base:
            path = os.path.join(base, "SolidCraft", "solidcraft-cli.exe")
            if os.path.isfile(path):
                return path
    raise FileNotFoundError("solidcraft-cli not found: install SolidCraft "
                            "(or put solidcraft-cli on PATH)")


class SolidCraftLive:
    def __init__(self, address: str = "127.0.0.1:7878", token: str | None = None):
        args = [find_cli(), "mcp", "--connect", address]
        if token:
            args += ["--token", token]
        extra = {}
        if sys.platform == "win32":
            extra["creationflags"] = subprocess.CREATE_NO_WINDOW   # no console from a windowed .exe
        if sys.stderr is None:                                     # windowed .exe has no stderr
            extra["stderr"] = subprocess.DEVNULL
        self.proc = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     text=True, encoding="utf-8", bufsize=1, **extra)
        self._id = 0
        self.request("initialize", {"protocolVersion": "2024-11-05", "capabilities": {},
                                    "clientInfo": {"name": "sine-driver", "version": "1"}})
        self._send({"jsonrpc": "2.0", "method": "notifications/initialized"})

    def _send(self, message: dict) -> None:
        self.proc.stdin.write(json.dumps(message) + "\n")
        self.proc.stdin.flush()

    def request(self, method: str, params: dict | None = None):
        self._id += 1
        self._send({"jsonrpc": "2.0", "id": self._id, "method": method, "params": params or {}})
        while True:
            line = self.proc.stdout.readline()
            if not line:
                raise RuntimeError("SolidCraft MCP connection closed")
            msg = json.loads(line)
            if msg.get("id") == self._id:
                if "error" in msg:
                    raise RuntimeError(msg["error"])
                return msg["result"]

    def tool(self, name: str, arguments: dict):
        result = self.request("tools/call", {"name": name, "arguments": arguments})
        text = "".join(c.get("text", "") for c in result.get("content", []) if c.get("type") == "text")
        if result.get("isError"):
            raise RuntimeError(f"{name}: {text}")
        try:
            return json.loads(text)
        except ValueError:
            return text

    def close(self) -> None:
        self.proc.stdin.close()
        self.proc.wait(timeout=10)
