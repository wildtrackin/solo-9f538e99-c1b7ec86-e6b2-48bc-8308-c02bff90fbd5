"""JSON file persistence for operating conditions and saved groove slots.

Atomic writes (temp file + os.replace) and a threading lock make the state
safe for the threaded HTTP server and robust across container restarts when
the data directory is mounted as a volume.
"""
from __future__ import annotations

import json
import os
import threading
import time
import uuid
from typing import Any, Dict, List


class StateStore:
    def __init__(self, path: str):
        self.path = path
        self._lock = threading.RLock()
        self._state: Dict[str, Any] = {
            "conditions": [{"W": 2.0, "U": 1.0}, {"W": 4.0, "U": 0.5}],
            "h_min": 0.1,
            "slots": [],
            "updated_at": None,
        }
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        self._load()

    def _load(self) -> None:
        try:
            with open(self.path, "r", encoding="utf-8") as f:
                data = json.load(f)
            if isinstance(data, dict):
                self._state.update({k: data[k] for k in self._state if k in data})
        except FileNotFoundError:
            self._save_locked()
        except (json.JSONDecodeError, OSError):
            # Corrupt state: keep defaults but do not overwrite the bad file
            # until the next explicit mutation.
            pass

    def _save_locked(self) -> None:
        self._state["updated_at"] = time.time()
        tmp = self.path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(self._state, f, ensure_ascii=False, indent=2)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, self.path)

    def get(self) -> Dict[str, Any]:
        with self._lock:
            return json.loads(json.dumps(self._state, ensure_ascii=False))

    def save_conditions(self, conditions: List[Dict[str, float]], h_min: float) -> None:
        with self._lock:
            self._state["conditions"] = conditions
            self._state["h_min"] = h_min
            self._save_locked()

    def add_slot(self, theta_g_deg: float, label: str | None = None) -> Dict[str, Any]:
        with self._lock:
            slot = {
                "id": "s_" + uuid.uuid4().hex[:12],
                "theta_g_deg": round(float(theta_g_deg) % 360.0, 6),
                "label": label or f"槽位 {theta_g_deg:.1f}°",
                "created_at": time.time(),
            }
            self._state.setdefault("slots", []).append(slot)
            self._save_locked()
            return dict(slot)

    def delete_slot(self, slot_id: str) -> bool:
        with self._lock:
            slots = self._state.get("slots", [])
            new = [s for s in slots if s.get("id") != slot_id]
            if len(new) == len(slots):
                return False
            self._state["slots"] = new
            self._save_locked()
            return True

    def clear_slots(self) -> None:
        with self._lock:
            self._state["slots"] = []
            self._save_locked()
