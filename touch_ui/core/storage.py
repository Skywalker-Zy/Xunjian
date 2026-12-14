"""Local JSON storage for current column QR results and scan history."""

from datetime import datetime
import json
from pathlib import Path
import tempfile
from uuid import uuid4


WORKSPACE_DIR = Path(__file__).resolve().parents[2]
QR_CODES_PATH = WORKSPACE_DIR / "camera" / "qr_codes.json"
DATA_DIR = WORKSPACE_DIR / "touch_ui" / "data"
HISTORY_PATH = DATA_DIR / "history.json"
MAX_HISTORY_ENTRIES = 500


def qr_sort_key(value: str):
    prefix, separator, _ = value.partition(":")
    if separator:
        try:
            return (0, int(prefix), value)
        except ValueError:
            pass
    return (1, 0, value)


def split_qr_code(value: str):
    prefix, separator, rest = value.partition(":")
    if separator:
        return prefix, rest
    return "-", value


def _atomic_write_json(path: Path, payload: dict):
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(
        mode="w", encoding="utf-8", dir=path.parent, delete=False
    ) as tmp:
        tmp_path = Path(tmp.name)
        try:
            json.dump(payload, tmp, ensure_ascii=False, indent=2)
            tmp.write("\n")
            tmp.close()
            tmp_path.replace(path)
        finally:
            tmp_path.unlink(missing_ok=True)


class StorageManager:
    """Manages camera/qr_codes.json (latest per column) and touch_ui/data/history.json."""

    def __init__(
        self,
        qr_codes_path: Path = QR_CODES_PATH,
        history_path: Path = HISTORY_PATH,
    ):
        self.qr_codes_path = qr_codes_path
        self.history_path = history_path
        self.history_path.parent.mkdir(parents=True, exist_ok=True)

    def load_columns(self) -> dict:
        if not self.qr_codes_path.exists():
            return {}
        try:
            raw = self.qr_codes_path.read_text(encoding="utf-8").strip()
            if not raw:
                return {}
            data = json.loads(raw)
        except (OSError, ValueError):
            return {}

        if isinstance(data, list):
            columns = {"1": [str(v) for v in data]}
        elif isinstance(data, dict) and isinstance(data.get("columns"), dict):
            columns = {}
            for key, values in data["columns"].items():
                if (
                    isinstance(key, str)
                    and key.isascii()
                    and key.isdecimal()
                    and not key.startswith("0")
                    and isinstance(values, list)
                ):
                    columns[key] = [str(v) for v in values if isinstance(v, str)]
        else:
            return {}

        return {k: columns[k] for k in sorted(columns, key=int)}

    def save_columns(self, columns: dict):
        ordered = {str(k): list(columns[k]) for k in sorted(columns, key=int)}
        _atomic_write_json(self.qr_codes_path, {"columns": ordered})

    def get_column(self, column: int) -> list:
        return list(self.load_columns().get(str(column), []))

    def set_column(self, column: int, codes: list):
        columns = self.load_columns()
        columns[str(column)] = sorted(dict.fromkeys(codes), key=qr_sort_key)
        self.save_columns(columns)

    def clear_column(self, column: int):
        columns = self.load_columns()
        if str(column) in columns:
            del columns[str(column)]
            self.save_columns(columns)

    def clear_all_columns(self):
        self.save_columns({})

    def load_history(self) -> list:
        if not self.history_path.exists():
            return []
        try:
            raw = self.history_path.read_text(encoding="utf-8").strip()
            if not raw:
                return []
            data = json.loads(raw)
        except (OSError, ValueError):
            return []
        entries = data.get("records", []) if isinstance(data, dict) else []
        return [item for item in entries if isinstance(item, dict)]

    def save_history(self, records: list):
        _atomic_write_json(self.history_path, {"records": records[:MAX_HISTORY_ENTRIES]})

    def append_history(
        self,
        column: int,
        state: str,
        codes: list,
        duration_s: float,
        reason: str = "",
    ) -> dict:
        sorted_codes = sorted(dict.fromkeys(codes), key=qr_sort_key)
        entry = {
            "id": f"{datetime.now().strftime('%Y%m%d_%H%M%S')}_{uuid4().hex[:6]}",
            "timestamp": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
            "column": int(column),
            "state": state,
            "duration_s": round(max(0.0, float(duration_s)), 1),
            "count": len(sorted_codes),
            "codes": sorted_codes,
            "reason": reason,
        }
        records = self.load_history()
        records.insert(0, entry)
        self.save_history(records)
        return entry

    def delete_history(self, entry_id: str):
        records = [r for r in self.load_history() if r.get("id") != entry_id]
        self.save_history(records)

    def clear_history(self):
        self.save_history([])

    def clear_all(self):
        self.clear_all_columns()
        self.clear_history()
