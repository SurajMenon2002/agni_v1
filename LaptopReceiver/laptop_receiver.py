"""
AGNI Laptop HTTP Receiver + Web UI Server (Zero-Dependency Python 3)

Endpoints:
  GET  /        -> Serves the AGNI Responder Web Console (index.html)
  GET  /latest  -> Returns latest peopleCount, timestamp, stale flag, and history
  POST /data    -> Accepts {"peopleCount": <int>} from Child ESP32-CAM or simulator
  POST /reset   -> Clears in-memory counters and history for a fresh bench run
"""

from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import socket
import threading

HOST = "0.0.0.0"
PORT = 5000
STALE_THRESHOLD_SECONDS = 10

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
INDEX_FILE = os.path.join(BASE_DIR, "index.html")
LOG_FILE = os.path.join(BASE_DIR, "agni_detections.jsonl")


def get_local_ipv4() -> str:
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("8.8.8.8", 80))
            return s.getsockname()[0]
    except Exception:
        return "127.0.0.1"


LOCAL_IP = get_local_ipv4()
SERVER_URL = f"http://{LOCAL_IP}:{PORT}/data"

state_lock = threading.Lock()
latest_state = {
    "peopleCount": 0,
    "lastUpdated": None,
    "totalPackets": 0,
    "serverUrl": SERVER_URL,
    "history": [],
}


class AgniRequestHandler(BaseHTTPRequestHandler):
    def _send_json(self, status_code: int, payload: dict) -> None:
        body = json.dumps(payload).encode("utf-8")
        self.send_response(status_code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_OPTIONS(self) -> None:
        self._send_json(204, {})

    def do_GET(self) -> None:
        if self.path == "/latest":
            with state_lock:
                snapshot = dict(latest_state)
                last_ts = snapshot["lastUpdated"]

            is_stale = True
            if last_ts:
                age = (datetime.now(timezone.utc) - datetime.fromisoformat(last_ts)).total_seconds()
                is_stale = age > STALE_THRESHOLD_SECONDS

            snapshot["stale"] = is_stale
            self._send_json(200, snapshot)
            return

        if self.path in ("/", "/index.html"):
            if os.path.exists(INDEX_FILE):
                with open(INDEX_FILE, "rb") as f:
                    html = f.read()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(html)))
                self.end_headers()
                self.wfile.write(html)
            else:
                self._send_json(500, {"error": f"Missing UI file: {INDEX_FILE}"})
            return

        self._send_json(404, {"error": "Not found"})

    def do_POST(self) -> None:
        if self.path == "/reset":
            with state_lock:
                latest_state["peopleCount"] = 0
                latest_state["lastUpdated"] = None
                latest_state["totalPackets"] = 0
                latest_state["history"] = []
            print("[RESET] Cleared telemetry history.")
            self._send_json(200, {"status": "reset"})
            return

        if self.path != "/data":
            self._send_json(404, {"error": "Unknown endpoint; expected POST /data"})
            return

        content_length = int(self.headers.get("Content-Length", 0))
        raw_body = self.rfile.read(content_length)

        try:
            data = json.loads(raw_body.decode("utf-8"))
            if "peopleCount" not in data or isinstance(data["peopleCount"], bool) or not isinstance(data["peopleCount"], int):
                raise ValueError("Payload must contain integer 'peopleCount'")
            count = data["peopleCount"]
        except Exception as exc:
            self._send_json(400, {"error": f"Invalid JSON payload: {exc}"})
            return

        now_iso = datetime.now(timezone.utc).isoformat()
        entry = {
            "peopleCount": count,
            "timestamp": now_iso,
            "sourceIp": self.client_address[0],
        }

        with state_lock:
            latest_state["peopleCount"] = count
            latest_state["lastUpdated"] = now_iso
            latest_state["totalPackets"] += 1
            latest_state["history"] = (latest_state["history"] + [entry])[-50:]

        with open(LOG_FILE, "a", encoding="utf-8") as f:
            f.write(json.dumps(entry) + "\n")

        print(f"[{now_iso}] Received from {self.client_address[0]} -> peopleCount = {count}")
        self._send_json(200, {"status": "ok", "peopleCount": count, "timestamp": now_iso})

    def log_message(self, format: str, *args) -> None:
        return


if __name__ == "__main__":
    server = ThreadingHTTPServer((HOST, PORT), AgniRequestHandler)
    print("====================================================")
    print("AGNI Laptop Receiver & Web UI Running")
    print(f"  Dashboard UI     : http://localhost:{PORT}")
    print(f"  Child Target URL : {SERVER_URL}")
    print(f"  JSON Poll URL    : http://{LOCAL_IP}:{PORT}/latest")
    print("====================================================")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down AGNI receiver.")
        server.server_close()