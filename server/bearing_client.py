"""ctypes binding to the C++ bearing solver library (libbearing.so).

The library exposes a JSON-in / JSON-out C ABI:
    char* bearing_request_json(const char* request);
    void  bearing_free_string(char*);
Python's ctypes releases the GIL around the foreign call, so the C++ internal
thread pool can run while the HTTP server handles other requests.
"""
from __future__ import annotations

import ctypes
import json
import os
from typing import Any, Dict


def default_lib_path() -> str:
    env = os.environ.get("BEARING_LIB")
    if env and os.path.exists(env):
        return env
    here = os.path.dirname(os.path.abspath(__file__))
    repo_root = os.path.dirname(here)
    candidates = [
        os.path.join(repo_root, "cpp", "build", "libbearing.so"),
        "/app/lib/libbearing.so",
        os.path.join(repo_root, "libbearing.so"),
        "libbearing.so",
    ]
    for p in candidates:
        if os.path.exists(p):
            return p
    return candidates[0]


class BearingLib:
    def __init__(self, path: str | None = None):
        self.path = path or default_lib_path()
        try:
            self._lib = ctypes.CDLL(self.path)
        except OSError as exc:  # pragma: no cover - environment specific
            raise RuntimeError(f"cannot load bearing library {self.path}: {exc}") from exc
        self._lib.bearing_version.restype = ctypes.c_char_p
        self._lib.bearing_request_json.argtypes = [ctypes.c_char_p]
        self._lib.bearing_request_json.restype = ctypes.c_void_p
        self._lib.bearing_free_string.argtypes = [ctypes.c_void_p]
        self._lib.bearing_free_string.restype = None

    def version(self) -> str:
        return self._lib.bearing_version().decode("utf-8", "replace")

    def request(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        data = json.dumps(payload, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
        ptr = self._lib.bearing_request_json(data)
        if not ptr:
            raise RuntimeError("bearing library returned null")
        try:
            raw = ctypes.string_at(ptr)
        finally:
            self._lib.bearing_free_string(ptr)
        try:
            return json.loads(raw.decode("utf-8"))
        except json.JSONDecodeError as exc:
            raise RuntimeError(f"bad JSON from solver: {exc}; head={raw[:200]!r}") from exc
