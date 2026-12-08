"""Loopback-only local HTML5 Canvas Web Studio for Unitree Box-Carrying Bench v2.0.0.

Zero external dependencies: uses Python stdlib http.server + Canvas 2D.
Security & safety controls:
  - Enforces loopback-only numeric binding (localhost -> 127.0.0.1, ::1) inside __init__
  - Rejects duplicate/malformed/non-loopback Host & Origin headers (DNS-rebinding defense)
  - Requires per-session ASCII URL-safe X-GUMA-Bench-Token header on all POST endpoints
  - Enforces strict Content-Length framing, exact byte reads, socket timeout, and worker cap
  - Rejects non-finite JSON (NaN/Inf/1e309) and deep recursion cleanly with 400 JSON
  - Keeps bodyless POST /api/abort unconditionally unthrottled and cancels active simulations
"""

from __future__ import annotations

import hmac
import json
import math
import re
import secrets
import socket
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Dict, Optional, Set, Tuple
from urllib.parse import urlsplit

from .fsm import BoxCarryFSM
from .mjcf_export import build_mujoco_scene_xml
from .simulator import get_robot_profiles, run_benchmark_suite, simulate_box_episode

LOOPBACK_HOSTS = frozenset({"127.0.0.1", "localhost", "::1"})
MAX_BODY_BYTES = 2 * 1024 * 1024
MAX_ABORT_BODY_BYTES = 4096
SOCKET_TIMEOUT_S = 5.0
MAX_CONCURRENT_WORK = 16
CSRF_HEADER = "X-GUMA-Bench-Token"

_CSRF_TOKEN_RE = re.compile(r"^[A-Za-z0-9_-]{16,128}$")
_ASCII_DIGITS_RE = re.compile(r"^[0-9]{1,10}$")
_PLACEHOLDER_RE = re.compile(r"__CSRF_TOKEN_JSON__|__PROFILES_JSON__")


def _reject_non_finite(token: str) -> None:
    raise ValueError(f"Non-finite JSON constant not allowed: {token!r}")


def _parse_finite_float(raw: str) -> float:
    val = float(raw)
    if not math.isfinite(val):
        raise ValueError(f"JSON float overflow/non-finite value: {raw!r}")
    return val


def _validate_and_map_loopback_host(host: Any) -> Tuple[str, str]:
    """Return (display_host, numeric_bind_host), mapping localhost -> 127.0.0.1."""
    if not isinstance(host, str):
        raise ValueError(f"host must be a string, got {type(host).__name__}")
    norm = host.strip().lower()
    if norm not in LOOPBACK_HOSTS:
        raise ValueError(
            f"Refusing non-loopback bind host {host!r}; allowed hosts: {sorted(LOOPBACK_HOSTS)}"
        )
    numeric = "127.0.0.1" if norm == "localhost" else norm
    return norm, numeric


def _safe_inline_json(obj: Any) -> str:
    return json.dumps(obj, ensure_ascii=True, allow_nan=False).replace("</", "<\\/")


def _render_studio_html(csrf_token: str) -> str:
    replacements = {
        "__CSRF_TOKEN_JSON__": _safe_inline_json(csrf_token),
        "__PROFILES_JSON__": _safe_inline_json(get_robot_profiles()),
    }
    return _PLACEHOLDER_RE.sub(lambda m: replacements[m.group(0)], _STUDIO_HTML_TEMPLATE)


class BoxCarryStudioServer(ThreadingHTTPServer):
    """Loopback-only threaded HTTP server hosting the Box-Carrying Physics Studio."""

    allow_reuse_address = True
    daemon_threads = True

    def __init__(
        self,
        server_address: Tuple[str, int],
        handler_cls: type[BaseHTTPRequestHandler] | None = None,
        *,
        csrf_token: Optional[str] = None,
    ) -> None:
        if not isinstance(server_address, tuple) or len(server_address) != 2:
            raise ValueError("server_address must be a (host, port) tuple")
        host, port = server_address
        display_host, bind_ip = _validate_and_map_loopback_host(host)
        if isinstance(port, bool) or not isinstance(port, int) or port < 0 or port > 65535:
            raise ValueError(f"port must be an integer in [0, 65535], got {port!r}")

        if csrf_token is None:
            session_nonce = secrets.token_urlsafe(24)
        else:
            if not isinstance(csrf_token, str) or _CSRF_TOKEN_RE.fullmatch(csrf_token) is None:
                raise ValueError("csrf_token must be an ASCII URL-safe string of 16..128 chars")
            session_nonce = csrf_token

        self.display_host = display_host
        self.bind_host = bind_ip
        self.address_family = socket.AF_INET6 if ":" in bind_ip else socket.AF_INET
        self.csrf_token = session_nonce
        self.state_lock = threading.Lock()
        self.active_sim_events: Set[threading.Event] = set()
        self.work_sem = threading.BoundedSemaphore(MAX_CONCURRENT_WORK)
        self.last_abort: Optional[Dict[str, Any]] = None
        self.last_episode_summary: Optional[Dict[str, Any]] = None
        self.studio_html = _render_studio_html(self.csrf_token)

        super().__init__((bind_ip, port), handler_cls or _StudioHandler)

    @property
    def base_url(self) -> str:
        host_fmt = f"[{self.display_host}]" if ":" in self.display_host else self.display_host
        return f"http://{host_fmt}:{self.server_port}"

    def signal_abort_all(self, reason: str) -> Dict[str, Any]:
        """Cancel all active simulations and latch an unconditional SAFE_ABORT."""
        fsm_res = BoxCarryFSM().abort(reason)
        with self.state_lock:
            for ev in list(self.active_sim_events):
                ev.set()
            self.last_abort = fsm_res
        return fsm_res


class _StudioHandler(BaseHTTPRequestHandler):
    server: BoxCarryStudioServer

    def setup(self) -> None:
        self.request.settimeout(SOCKET_TIMEOUT_S)
        super().setup()

    def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
        return

    def _send_json(self, status: int, payload: Dict[str, Any], *, close: bool = False) -> None:
        body = json.dumps(payload, ensure_ascii=True, allow_nan=False).encode("utf-8")
        if close:
            self.close_connection = True
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        if close:
            self.send_header("Connection", "close")
        self.end_headers()
        self.wfile.write(body)

    def _send_html(self, html_text: str) -> None:
        body = html_text.encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        self.end_headers()
        self.wfile.write(body)

    def _validate_host_and_origin(self) -> Optional[str]:
        host_vals = self.headers.get_all("Host") or []
        if len(host_vals) != 1 or not host_vals[0].strip():
            return "Expected exactly one Host header"
        host_hdr = host_vals[0].strip()
        try:
            parsed_host = urlsplit(f"http://{host_hdr}")
            host_port = parsed_host.port
        except ValueError:
            return "Malformed Host header"
        if (
            parsed_host.username is not None
            or parsed_host.password is not None
            or parsed_host.path not in ("", "/")
            or parsed_host.query
            or parsed_host.fragment
        ):
            return "Malformed Host header"
        hostname = (parsed_host.hostname or "").lower()
        if hostname not in LOOPBACK_HOSTS:
            return f"Rejected non-loopback Host {hostname!r}"
        effective_host_port = host_port if host_port is not None else 80
        if host_port is not None and host_port != self.server.server_port:
            return f"Rejected Host port mismatch {host_port}"
        if host_port is None and self.server.server_port != 80:
            effective_host_port = self.server.server_port

        origin_vals = self.headers.get_all("Origin") or []
        if len(origin_vals) > 1:
            return "Duplicate Origin headers rejected"
        if len(origin_vals) == 1:
            origin_hdr = origin_vals[0].strip()
            try:
                parsed_org = urlsplit(origin_hdr)
                org_port = parsed_org.port
            except ValueError:
                return "Malformed Origin header"
            if (
                parsed_org.username is not None
                or parsed_org.password is not None
                or parsed_org.path not in ("", "/")
                or parsed_org.query
                or parsed_org.fragment
            ):
                return "Malformed Origin header"
            org_host = (parsed_org.hostname or "").lower()
            effective_org_port = org_port if org_port is not None else (443 if parsed_org.scheme == "https" else 80)
            if parsed_org.scheme != "http" or org_host != hostname or effective_org_port != effective_host_port:
                return f"Rejected Origin mismatch {origin_hdr!r}"
        return None

    def _validate_csrf(self) -> bool:
        vals = self.headers.get_all(CSRF_HEADER) or []
        if len(vals) != 1 or not vals[0]:
            return False
        got = vals[0]
        return hmac.compare_digest(got.encode("utf-8", errors="surrogatepass"), self.server.csrf_token.encode("utf-8"))

    def _read_exact_body(self, max_bytes: int, *, allow_missing_length: bool = False) -> Tuple[Optional[bytes], Optional[Tuple[int, str]]]:
        te_vals = self.headers.get_all("Transfer-Encoding") or []
        if te_vals:
            return None, (411, "Transfer-Encoding is not supported; provide Content-Length")
        cl_vals = self.headers.get_all("Content-Length") or []
        if len(cl_vals) == 0:
            if allow_missing_length:
                return b"", None
            return None, (411, "Missing Content-Length header")
        if len(cl_vals) > 1:
            return None, (400, "Duplicate Content-Length headers rejected")
        raw_len = cl_vals[0].strip()
        if _ASCII_DIGITS_RE.fullmatch(raw_len) is None:
            return None, (400, "Invalid Content-Length header")
        length = int(raw_len)
        if length > max_bytes:
            return None, (413, f"Request body exceeds {max_bytes} byte limit")
        if length == 0:
            return b"", None
        chunks = bytearray()
        remaining = length
        try:
            while remaining > 0:
                piece = self.rfile.read(remaining)
                if not piece:
                    return None, (400, "Truncated request body")
                chunks.extend(piece)
                remaining -= len(piece)
        except (TimeoutError, socket.timeout, OSError):
            return None, (408, "Timed out reading request body")
        return bytes(chunks), None

    def _read_json_object(self) -> Tuple[Optional[Dict[str, Any]], Optional[Tuple[int, str]]]:
        raw, err = self._read_exact_body(MAX_BODY_BYTES, allow_missing_length=False)
        if err is not None:
            return None, err
        assert raw is not None
        if not raw:
            return {}, None
        try:
            parsed = json.loads(
                raw.decode("utf-8"),
                parse_constant=_reject_non_finite,
                parse_float=_parse_finite_float,
            )
        except (UnicodeDecodeError, json.JSONDecodeError, ValueError, RecursionError) as exc:
            return None, (400, f"Invalid JSON body: {exc}")
        if not isinstance(parsed, dict):
            return None, (400, "JSON body must be an object")
        return parsed, None

    def do_GET(self) -> None:  # noqa: N802
        err = self._validate_host_and_origin()
        if err is not None:
            self._send_json(403, {"passed": False, "error": err}, close=True)
            return

        path = urlsplit(self.path).path
        if path in ("/", "/index.html"):
            self._send_html(self.server.studio_html)
            return
        if path == "/api/profiles":
            with self.server.state_lock:
                last_abort = self.server.last_abort
                last_summary = self.server.last_episode_summary
            self._send_json(
                200,
                {
                    "schema": "guma_box_profiles/2.0.0",
                    "profiles": get_robot_profiles(),
                    "last_abort": last_abort,
                    "last_episode_summary": last_summary,
                },
            )
            return
        self._send_json(404, {"passed": False, "error": f"Unknown endpoint {path!r}"})

    def do_POST(self) -> None:  # noqa: N802
        err = self._validate_host_and_origin()
        if err is not None:
            self._send_json(403, {"passed": False, "error": err}, close=True)
            return
        if not self._validate_csrf():
            self._send_json(403, {"passed": False, "error": f"Missing or invalid {CSRF_HEADER} header"})
            return

        path = urlsplit(self.path).path

        # Unconditional E-stop: bypasses worker throttle, accepts bodyless POST, cancels active simulations
        if path == "/api/abort":
            raw, read_err = self._read_exact_body(MAX_ABORT_BODY_BYTES, allow_missing_length=True)
            if read_err is not None:
                code, msg = read_err
                self._send_json(code, {"passed": False, "error": msg}, close=True)
                return
            reason = "operator_web_estop"
            if raw:
                try:
                    parsed = json.loads(raw.decode("utf-8"), parse_constant=_reject_non_finite, parse_float=_parse_finite_float)
                    if isinstance(parsed, dict) and parsed.get("reason") is not None:
                        reason = str(parsed["reason"])[:120]
                except (UnicodeDecodeError, json.JSONDecodeError, ValueError, RecursionError):
                    # Reverse/abort action NEVER fails closed on optional metadata
                    reason = "operator_web_estop"
            fsm_res = self.server.signal_abort_all(reason)
            self._send_json(200, {"schema": "guma_box_abort/2.0.0", "passed": True, **fsm_res})
            return

        body, read_err = self._read_json_object()
        if read_err is not None:
            code, msg = read_err
            self._send_json(code, {"passed": False, "error": msg}, close=(code in (400, 408, 411, 413)))
            return
        assert body is not None

        if not self.server.work_sem.acquire(blocking=False):
            self._send_json(503, {"passed": False, "error": "Studio worker pool busy; retry shortly"})
            return

        try:
            if path == "/api/simulate":
                cancel_ev = threading.Event()
                with self.server.state_lock:
                    self.server.active_sim_events.add(cancel_ev)
                try:
                    ep = simulate_box_episode(
                        robot_profile=body.get("robot_profile", "g1_29dof"),
                        box_mass_kg=body.get("box_mass_kg", 2.2),
                        box_width_m=body.get("box_width_m", 0.30),
                        box_height_m=body.get("box_height_m", 0.24),
                        box_depth_m=body.get("box_depth_m", 0.28),
                        table_height_m=body.get("table_height_m"),
                        grasp_x_m=body.get("grasp_x_m"),
                        carry_distance_m=body.get("carry_distance_m", 2.4),
                        friction_mu=body.get("friction_mu", 0.55),
                        push_impulse_n=body.get("push_impulse_n", 0.0),
                        push_at_s=body.get("push_at_s", 4.8),
                        push_duration_s=body.get("push_duration_s", 0.25),
                        hz=body.get("hz", 50),
                        run_id=body.get("run_id", "studio_box_sim"),
                        include_frames=True,
                        cancel_event=cancel_ev,
                    )
                finally:
                    with self.server.state_lock:
                        self.server.active_sim_events.discard(cancel_ev)
                with self.server.state_lock:
                    self.server.last_episode_summary = ep["summary"]
                self._send_json(200, ep)
                return

            if path == "/api/benchmark":
                episodes = body.get("episodes", 20)
                if isinstance(episodes, int) and not isinstance(episodes, bool) and episodes > 200:
                    raise ValueError("HTTP benchmark endpoint caps episodes at 200; use CLI for larger sweeps")
                rep = run_benchmark_suite(
                    robot_profile=body.get("robot_profile", "g1_29dof"),
                    episodes=episodes,
                    seed=body.get("seed", 42),
                    push_max_n=body.get("push_max_n", 160.0),
                    min_friction_mu=body.get("min_friction_mu", 0.25),
                    max_friction_mu=body.get("max_friction_mu", 0.75),
                    allow_overload_stress=body.get("allow_overload_stress", False),
                    hz=body.get("hz", 50),
                )
                self._send_json(200, rep)
                return

            if path == "/api/export-mjcf":
                profile = body.get("robot_profile", "g1_29dof")
                xml_text = build_mujoco_scene_xml(
                    robot_profile=profile,
                    box_mass_kg=body.get("box_mass_kg", 2.2),
                    box_width_m=body.get("box_width_m", 0.30),
                    box_height_m=body.get("box_height_m", 0.24),
                    box_depth_m=body.get("box_depth_m", 0.28),
                    table_height_m=body.get("table_height_m"),
                    grasp_x_m=body.get("grasp_x_m"),
                    carry_distance_m=body.get("carry_distance_m", 2.4),
                    friction_mu=body.get("friction_mu", 0.55),
                    scene_name=body.get("scene_name", f"{profile}_box_carrying_scene"),
                )
                self._send_json(
                    200,
                    {
                        "schema": "guma_box_mjcf_export/2.0.0",
                        "passed": True,
                        "filename": f"{profile}_box_carrying_scene.xml",
                        "xml": xml_text,
                    },
                )
                return
        except (ValueError, TypeError, OverflowError) as exc:
            self._send_json(400, {"passed": False, "error": str(exc)})
            return
        finally:
            self.server.work_sem.release()

        self._send_json(404, {"passed": False, "error": f"Unknown endpoint {path!r}"})


def create_studio_server(host: str = "127.0.0.1", port: int = 8766) -> BoxCarryStudioServer:
    """Create a loopback-only BoxCarryStudioServer instance."""
    return BoxCarryStudioServer((host, port))


def serve_studio(host: str = "127.0.0.1", port: int = 8766, open_browser: bool = False) -> int:
    """Run the local Box-Carrying Physics Studio until KeyboardInterrupt."""
    srv = create_studio_server(host=host, port=port)
    print(f"Unitree Box-Carrying Studio running at {srv.base_url} (Ctrl+C to stop)", flush=True)
    if open_browser:
        webbrowser.open(srv.base_url)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.server_close()
    return 0


_STUDIO_HTML_TEMPLATE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Unitree Box-Carrying Studio v2.0</title>
<style>
  :root {
    --bg: #0b1120;
    --panel: #111827;
    --panel-2: #1e293b;
    --border: #263449;
    --text: #e2e8f0;
    --muted: #94a3b8;
    --accent: #38bdf8;
    --ok: #22c55e;
    --warn: #f59e0b;
    --danger: #ef4444;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; font-family: system-ui, -apple-system, Segoe UI, Roboto, sans-serif;
    background: var(--bg); color: var(--text); display: grid;
    grid-template-columns: 320px 1fr; min-height: 100vh;
  }
  aside {
    background: var(--panel); border-right: 1px solid var(--border);
    padding: 16px; display: flex; flex-direction: column; gap: 12px; overflow-y: auto;
  }
  h1 { font-size: 16px; margin: 0; letter-spacing: 0.01em; }
  .sub { font-size: 12px; color: var(--muted); margin: 2px 0 8px 0; }
  .group { background: var(--panel-2); border: 1px solid var(--border); border-radius: 10px; padding: 12px; }
  .group h2 { font-size: 12px; text-transform: uppercase; letter-spacing: 0.06em; color: var(--muted); margin: 0 0 10px 0; }
  label { display: flex; justify-content: space-between; font-size: 12px; margin-bottom: 4px; color: var(--text); }
  label span.val { color: var(--accent); font-family: ui-monospace, Consolas, monospace; }
  input[type="range"], select { width: 100%; margin-bottom: 10px; }
  select {
    background: var(--bg); color: var(--text); border: 1px solid var(--border);
    border-radius: 6px; padding: 6px 8px; font-size: 13px;
  }
  .btn-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; }
  button {
    border: 1px solid var(--border); background: #1d4ed8; color: #fff;
    padding: 9px 10px; border-radius: 8px; font-weight: 600; font-size: 12px;
    cursor: pointer; transition: opacity 0.15s;
  }
  button:hover { opacity: 0.92; }
  button.secondary { background: #334155; }
  button.warn { background: #b45309; }
  button.danger { background: #b91c1c; width: 100%; font-size: 13px; padding: 11px; border-color: #ef4444; }
  main { padding: 16px; display: flex; flex-direction: column; gap: 12px; min-width: 0; }
  .topbar { display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between; gap: 10px; }
  .pill {
    display: inline-flex; align-items: center; gap: 6px; padding: 5px 12px;
    border-radius: 999px; font-size: 12px; font-weight: 700; letter-spacing: 0.04em;
    background: #1e293b; border: 1px solid var(--border); text-transform: uppercase;
  }
  .pill.ok { background: rgba(34, 197, 94, 0.16); border-color: var(--ok); color: #86efac; }
  .pill.danger { background: rgba(239, 68, 68, 0.18); border-color: var(--danger); color: #fca5a5; }
  .pill.warn { background: rgba(245, 158, 11, 0.18); border-color: var(--warn); color: #fde68a; }
  .canvas-card {
    background: var(--panel); border: 1px solid var(--border); border-radius: 12px;
    padding: 12px; display: flex; flex-direction: column; gap: 8px;
  }
  canvas { width: 100%; height: 340px; background: #070c18; border-radius: 8px; display: block; }
  .scrub { display: flex; align-items: center; gap: 10px; font-size: 12px; color: var(--muted); }
  .scrub input { flex: 1; margin: 0; }
  .metrics { display: grid; grid-template-columns: repeat(4, minmax(130px, 1fr)); gap: 10px; }
  .card {
    background: var(--panel); border: 1px solid var(--border); border-radius: 10px; padding: 12px;
  }
  .card .k { font-size: 11px; color: var(--muted); text-transform: uppercase; }
  .card .v { font-size: 20px; font-weight: 700; margin-top: 4px; font-family: ui-monospace, Consolas, monospace; }
  .bar { height: 6px; background: #1e293b; border-radius: 999px; overflow: hidden; margin-top: 8px; }
  .bar > div { height: 100%; background: var(--accent); width: 0%; transition: width 0.06s; }
  .bench-box {
    background: var(--panel); border: 1px solid var(--border); border-radius: 10px;
    padding: 12px; font-size: 12px; line-height: 1.5; color: var(--muted);
  }
  .bench-box strong { color: var(--text); }
  @media (max-width: 900px) {
    body { grid-template-columns: 1fr; }
    .metrics { grid-template-columns: repeat(2, 1fr); }
  }
</style>
</head>
<body>
<aside>
  <div>
    <h1>Unitree Box-Carrying Studio</h1>
    <div class="sub">50 Hz Physics &amp; 7-State FSM Benchmark (v2.0.0)</div>
  </div>

  <div class="group">
    <h2>Robot &amp; Payload</h2>
    <label for="robot_profile">Humanoid Profile</label>
    <select id="robot_profile">
      <option value="g1_29dof">Unitree G1 (29-DoF · 3.0 kg cap)</option>
      <option value="h2x_31dof">Unitree H2-X (31-DoF · 5.0 kg cap)</option>
    </select>

    <label>Box Mass <span class="val" id="v_mass">2.20 kg</span></label>
    <input id="box_mass_kg" type="range" min="0.5" max="6.0" step="0.1" value="2.2">

    <label>Box Width <span class="val" id="v_width">0.30 m</span></label>
    <input id="box_width_m" type="range" min="0.14" max="0.48" step="0.01" value="0.30">

    <label>Table Height <span class="val" id="v_table">0.74 m</span></label>
    <input id="table_height_m" type="range" min="0.45" max="1.20" step="0.01" value="0.74">

    <label>Carry Distance <span class="val" id="v_dist">2.40 m</span></label>
    <input id="carry_distance_m" type="range" min="0.8" max="6.0" step="0.1" value="2.4">
  </div>

  <div class="group">
    <h2>Contact &amp; Disturbance</h2>
    <label>Grip Friction &mu; <span class="val" id="v_mu">0.55</span></label>
    <input id="friction_mu" type="range" min="0.15" max="1.00" step="0.01" value="0.55">

    <label>Push Impulse <span class="val" id="v_push">0 N</span></label>
    <input id="push_impulse_n" type="range" min="0" max="240" step="5" value="0">

    <label>Push Time <span class="val" id="v_push_t">4.80 s</span></label>
    <input id="push_at_s" type="range" min="1.5" max="9.0" step="0.1" value="4.8">
  </div>

  <div class="btn-grid">
    <button id="btn_run">Run 50 Hz Sim</button>
    <button id="btn_push" class="warn">Push 160 N</button>
    <button id="btn_bench" class="secondary">20-Ep Sweep</button>
    <button id="btn_play" class="secondary">Pause</button>
    <button id="btn_replay" class="secondary">Replay JSON</button>
    <button id="btn_mjcf" class="secondary">MuJoCo MJCF</button>
  </div>

  <button id="btn_abort" class="danger">SAFE ABORT (E-STOP · Space)</button>
</aside>

<main>
  <div class="topbar">
    <div id="state_pill" class="pill ok">STATE: APPROACH</div>
    <div id="status_text" class="sub">Offline 50 Hz rigid-body simulation (no physical hardware actuated)</div>
  </div>

  <div class="canvas-card">
    <canvas id="scene" width="960" height="340"></canvas>
    <div class="scrub">
      <span id="time_lbl">t = 0.00 s</span>
      <input id="scrubber" type="range" min="0" max="1" step="1" value="0">
      <span id="frame_lbl">0 / 0</span>
    </div>
  </div>

  <div class="metrics">
    <div class="card">
      <div class="k">Shoulder Torque (0.90x cap)</div>
      <div class="v" id="m_torque">0.00x</div>
      <div class="bar"><div id="b_torque"></div></div>
    </div>
    <div class="card">
      <div class="k">Grip Slip Margin</div>
      <div class="v" id="m_slip">--</div>
      <div class="bar"><div id="b_slip"></div></div>
    </div>
    <div class="card">
      <div class="k">Torso Pitch / grav_z</div>
      <div class="v" id="m_tilt">0.0&deg;</div>
      <div class="bar"><div id="b_tilt"></div></div>
    </div>
    <div class="card">
      <div class="k">Episode Outcome</div>
      <div class="v" id="m_outcome">READY</div>
      <div class="bar"><div id="b_outcome"></div></div>
    </div>
  </div>

  <div class="bench-box" id="bench_box">
    <strong>Benchmark Summary:</strong> Click <strong>Run 50 Hz Sim</strong> to animate a full pickup-carry-place cycle,
    <strong>Push 160 N</strong> to trigger a ZMP tilt breach into deterministic <code>SAFE_ABORT</code>,
    or <strong>20-Ep Sweep</strong> to run seeded Monte-Carlo domain randomization.
  </div>
</main>

<script>
const CSRF_TOKEN = __CSRF_TOKEN_JSON__;
const PROFILES = __PROFILES_JSON__;

let CURRENT_EP = null;
let FRAME_IDX = 0;
let PLAYING = true;
let SIM_SEQ = 0;
let BENCH_SEQ = 0;
let PLAY_ORIGIN_MS = null;
let PLAY_ORIGIN_FRAME = 0;

function resetPlayClock() {
  PLAY_ORIGIN_MS = performance.now();
  PLAY_ORIGIN_FRAME = FRAME_IDX;
}

function numOr(elId, fallback) {
  const raw = Number(document.getElementById(elId).value);
  return Number.isFinite(raw) ? raw : fallback;
}

function readParams() {
  const profile = document.getElementById("robot_profile").value;
  return {
    robot_profile: profile,
    box_mass_kg: numOr("box_mass_kg", 2.2),
    box_width_m: numOr("box_width_m", 0.30),
    table_height_m: numOr("table_height_m", 0.74),
    carry_distance_m: numOr("carry_distance_m", 2.4),
    friction_mu: numOr("friction_mu", 0.55),
    push_impulse_n: numOr("push_impulse_n", 0.0),
    push_at_s: numOr("push_at_s", 4.8)
  };
}

function syncLabels() {
  document.getElementById("v_mass").textContent = numOr("box_mass_kg", 2.2).toFixed(2) + " kg";
  document.getElementById("v_width").textContent = numOr("box_width_m", 0.30).toFixed(2) + " m";
  document.getElementById("v_table").textContent = numOr("table_height_m", 0.74).toFixed(2) + " m";
  document.getElementById("v_dist").textContent = numOr("carry_distance_m", 2.4).toFixed(2) + " m";
  document.getElementById("v_mu").textContent = numOr("friction_mu", 0.55).toFixed(2);
  document.getElementById("v_push").textContent = numOr("push_impulse_n", 0).toFixed(0) + " N";
  document.getElementById("v_push_t").textContent = numOr("push_at_s", 4.8).toFixed(2) + " s";
}

async function apiPost(path, payload) {
  const headers = { "X-GUMA-Bench-Token": CSRF_TOKEN };
  const opts = { method: "POST", headers: headers };
  if (payload !== null && payload !== undefined) {
    headers["Content-Type"] = "application/json";
    opts.body = JSON.stringify(payload);
  }
  const res = await fetch(path, opts);
  const data = await res.json();
  if (!res.ok) {
    throw new Error(data.error || ("HTTP " + res.status));
  }
  return data;
}

async function runSimulation() {
  const seq = ++SIM_SEQ;
  const params = readParams();
  document.getElementById("status_text").textContent = "Running 50 Hz simulation...";
  try {
    const ep = await apiPost("/api/simulate", params);
    if (seq !== SIM_SEQ) return;
    CURRENT_EP = ep;
    FRAME_IDX = 0;
    PLAYING = true;
    resetPlayClock();
    document.getElementById("btn_play").textContent = "Pause";
    const sc = document.getElementById("scrubber");
    sc.max = String(Math.max(0, (ep.frames || []).length - 1));
    sc.value = "0";
    const s = ep.summary;
    document.getElementById("status_text").textContent =
      ep.robot_label + " · " + s.frame_count + " frames @ " + ep.hz + " Hz · replay_passed=" + s.replay_passed;
    renderCurrentFrame();
  } catch (err) {
    if (seq !== SIM_SEQ) return;
    document.getElementById("status_text").textContent = "Error: " + err.message;
  }
}

async function runBenchmark() {
  const seq = ++BENCH_SEQ;
  const p = readParams();
  const box = document.getElementById("bench_box");
  box.textContent = "Running 20-episode seeded Monte-Carlo sweep...";
  try {
    const rep = await apiPost("/api/benchmark", {
      robot_profile: p.robot_profile,
      episodes: 20,
      seed: 42,
      push_max_n: Math.max(120, p.push_impulse_n)
    });
    if (seq !== BENCH_SEQ) return;
    const agg = rep.aggregate;
    const causes = Object.keys(agg.abort_breakdown).length
      ? Object.entries(agg.abort_breakdown).map(([k, v]) => k + ": " + v).join(", ")
      : "none";
    box.textContent =
      "Monte-Carlo Sweep (" + rep.robot_label + ", n=" + rep.episodes + ", seed=" + rep.seed + "): " +
      "Success Rate " + agg.success_rate_pct + "% (" + agg.completed_cycles + "/" + rep.episodes + ") · " +
      "Safe Aborts " + agg.safe_aborts + " (" + causes + ") · " +
      "Mean Peak Torque " + agg.mean_peak_torque_ratio.toFixed(3) + "x · " +
      "Max Tilt " + agg.max_peak_tilt_deg.toFixed(1) + "\u00b0";
  } catch (err) {
    if (seq !== BENCH_SEQ) return;
    box.textContent = "Benchmark error: " + err.message;
  }
}

async function triggerSafeAbort() {
  // Invalidate any pending simulation response so it cannot restart playback after E-stop
  SIM_SEQ += 1;
  PLAYING = false;
  document.getElementById("btn_play").textContent = "Play";
  try {
    const res = await apiPost("/api/abort", null);
    const pill = document.getElementById("state_pill");
    pill.textContent = "STATE: " + res.state.toUpperCase() + " (" + res.reason + ")";
    pill.className = "pill danger";
    document.getElementById("m_outcome").textContent = "E-STOP";
    document.getElementById("b_outcome").style.width = "100%";
    document.getElementById("b_outcome").style.background = "#ef4444";
    document.getElementById("status_text").textContent = "Unconditional SAFE_ABORT latched via POST /api/abort";
  } catch (err) {
    document.getElementById("status_text").textContent = "Abort error: " + err.message;
  }
}

function downloadBlob(filename, content, mime) {
  const blob = new Blob([content], { type: mime });
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

function renderCurrentFrame() {
  if (!CURRENT_EP || !CURRENT_EP.frames || !CURRENT_EP.frames.length) return;
  const frames = CURRENT_EP.frames;
  const idx = Math.max(0, Math.min(frames.length - 1, FRAME_IDX));
  const fr = frames[idx];
  const p = CURRENT_EP.params;
  const sum = CURRENT_EP.summary;

  document.getElementById("scrubber").value = String(idx);
  document.getElementById("time_lbl").textContent = "t = " + fr.t_s.toFixed(2) + " s";
  document.getElementById("frame_lbl").textContent = (idx + 1) + " / " + frames.length;

  const pill = document.getElementById("state_pill");
  const isAbort = fr.state === "safe_abort";
  pill.textContent = "STATE: " + fr.state.toUpperCase() + (isAbort && sum.abort_reason ? " (" + sum.abort_reason + ")" : "");
  pill.className = isAbort ? "pill danger" : (fr.torque_ratio > 0.80 ? "pill warn" : "pill ok");

  document.getElementById("m_torque").textContent = fr.torque_ratio.toFixed(2) + "x";
  const bt = document.getElementById("b_torque");
  bt.style.width = Math.min(100, fr.torque_ratio * 100).toFixed(1) + "%";
  bt.style.background = fr.torque_ratio > 0.90 ? "#ef4444" : (fr.torque_ratio > 0.78 ? "#f59e0b" : "#22c55e");

  const slipEl = document.getElementById("m_slip");
  const bs = document.getElementById("b_slip");
  if (fr.slip_margin === null) {
    slipEl.textContent = "IDLE";
    bs.style.width = "10%";
    bs.style.background = "#64748b";
  } else {
    slipEl.textContent = (fr.slip_margin >= 0 ? "+" : "") + (fr.slip_margin * 100).toFixed(0) + "%";
    bs.style.width = Math.max(4, Math.min(100, (fr.slip_margin + 0.5) * 80)).toFixed(1) + "%";
    bs.style.background = fr.slip_margin < 0 ? "#ef4444" : (fr.slip_margin < 0.15 ? "#f59e0b" : "#22c55e");
  }

  document.getElementById("m_tilt").textContent = fr.torso_pitch_deg.toFixed(1) + "\u00b0 (" + fr.torso_grav_z.toFixed(2) + ")";
  const bti = document.getElementById("b_tilt");
  bti.style.width = Math.min(100, Math.abs(fr.torso_pitch_deg) / 60.0 * 100).toFixed(1) + "%";
  bti.style.background = fr.torso_grav_z > -0.50 ? "#ef4444" : (Math.abs(fr.torso_pitch_deg) > 15 ? "#f59e0b" : "#38bdf8");

  const mo = document.getElementById("m_outcome");
  const bo = document.getElementById("b_outcome");
  if (sum.safe_aborted) {
    mo.textContent = "SAFE ABORT";
    bo.style.width = "100%";
    bo.style.background = "#ef4444";
  } else {
    mo.textContent = sum.completed_cycle ? "CYCLE PASS" : "RUNNING";
    bo.style.width = "100%";
    bo.style.background = "#22c55e";
  }

  drawCanvas(fr, p);
}

function drawCanvas(fr, p) {
  const cv = document.getElementById("scene");
  const ctx = cv.getContext("2d");
  const W = cv.width;
  const H = cv.height;
  ctx.clearRect(0, 0, W, H);

  const worldMinX = -1.2;
  const worldMaxX = Math.max(3.6, p.carry_distance_m + 1.4);
  const floorY = H - 46;
  const scaleX = (W - 80) / (worldMaxX - worldMinX);
  const scaleY = 145;
  const sx = (x) => 40 + (x - worldMinX) * scaleX;
  const sy = (z) => floorY - z * scaleY;

  ctx.strokeStyle = "#1e293b";
  ctx.lineWidth = 1;
  for (let gx = Math.ceil(worldMinX); gx <= Math.floor(worldMaxX); gx++) {
    const px = sx(gx);
    ctx.beginPath(); ctx.moveTo(px, 20); ctx.lineTo(px, floorY); ctx.stroke();
    ctx.fillStyle = "#64748b";
    ctx.font = "11px ui-monospace, monospace";
    ctx.fillText(gx + "m", px - 8, floorY + 18);
  }
  ctx.strokeStyle = "#334155";
  ctx.lineWidth = 2;
  ctx.beginPath(); ctx.moveTo(20, floorY); ctx.lineTo(W - 20, floorY); ctx.stroke();

  const tblTopY = sy(p.table_height_m);
  const tblW = Math.max(46, 0.56 * scaleX);
  const drawTable = (xCenter, label, color) => {
    const tx = sx(xCenter) - tblW / 2;
    ctx.fillStyle = "#1e293b";
    ctx.fillRect(tx + 8, tblTopY, tblW - 16, floorY - tblTopY);
    ctx.fillStyle = color;
    ctx.fillRect(tx, tblTopY - 6, tblW, 8);
    ctx.fillStyle = "#94a3b8";
    ctx.font = "11px sans-serif";
    ctx.fillText(label, tx + 4, floorY + 34);
  };
  drawTable(p.grasp_x_m + 0.10, "PICKUP", "#16a34a");
  drawTable(p.grasp_x_m + 0.10 + p.carry_distance_m, "DROPOFF", "#2563eb");

  const spec = PROFILES[CURRENT_EP.robot_profile] || PROFILES.g1_29dof;
  const rx = sx(fr.robot_x_m);
  const pitch = (fr.torso_pitch_deg * Math.PI) / 180.0;
  const hipZ = spec.com_height_m * 0.85;
  const shZ = spec.shoulder_height_m;
  const torsoLen = (shZ - hipZ) * scaleY;
  const hipX = rx;
  const hipY = sy(hipZ);
  const shX = hipX + Math.sin(pitch) * torsoLen;
  const shY = hipY - Math.cos(pitch) * torsoLen;

  const stride = (fr.state === "carry" || fr.state === "approach") ? Math.sin(fr.t_s * 10.0) * 14 : 0;
  ctx.strokeStyle = fr.state === "safe_abort" ? "#ef4444" : "#38bdf8";
  ctx.lineWidth = 5;
  ctx.lineCap = "round";
  ctx.beginPath(); ctx.moveTo(hipX, hipY); ctx.lineTo(rx - 8 + stride, floorY); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(hipX, hipY); ctx.lineTo(rx + 8 - stride, floorY); ctx.stroke();

  ctx.strokeStyle = fr.state === "safe_abort" ? "#f87171" : "#e2e8f0";
  ctx.lineWidth = 8;
  ctx.beginPath(); ctx.moveTo(hipX, hipY); ctx.lineTo(shX, shY); ctx.stroke();
  ctx.fillStyle = fr.state === "safe_abort" ? "#ef4444" : "#38bdf8";
  ctx.beginPath(); ctx.arc(shX + Math.sin(pitch) * 18, shY - Math.cos(pitch) * 18, 11, 0, Math.PI * 2); ctx.fill();

  const bw = Math.max(24, p.box_depth_m * scaleX);
  const bh = Math.max(20, p.box_height_m * scaleY);
  const bx = sx(fr.box_x_m) - bw / 2;
  const by = sy(fr.box_z_m) - bh / 2;
  ctx.fillStyle = fr.state === "safe_abort" ? "#dc2626" : ((fr.slip_margin !== null && fr.slip_margin < 0.12) ? "#d97706" : "#c2884f");
  ctx.strokeStyle = "#fde68a";
  ctx.lineWidth = 2;
  ctx.fillRect(bx, by, bw, bh);
  ctx.strokeRect(bx, by, bw, bh);

  const handX = fr.grasping ? sx(fr.box_x_m) : (shX + 26);
  const handY = fr.grasping ? sy(fr.box_z_m) : (shY + 26);
  const elbowX = (shX + handX) * 0.5 - 6;
  const elbowY = (shY + handY) * 0.5 + 16;
  ctx.strokeStyle = "#94a3b8";
  ctx.lineWidth = 5;
  ctx.beginPath(); ctx.moveTo(shX, shY); ctx.lineTo(elbowX, elbowY); ctx.lineTo(handX, handY); ctx.stroke();

  if (fr.active_push_n > 0) {
    const ay = (hipY + shY) * 0.5;
    ctx.strokeStyle = "#ef4444";
    ctx.fillStyle = "#ef4444";
    ctx.lineWidth = 4;
    ctx.beginPath(); ctx.moveTo(shX - 74, ay); ctx.lineTo(shX - 14, ay); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(shX - 14, ay); ctx.lineTo(shX - 26, ay - 7); ctx.lineTo(shX - 26, ay + 7); ctx.closePath(); ctx.fill();
    ctx.font = "bold 12px ui-monospace, monospace";
    ctx.fillText("PUSH " + fr.active_push_n.toFixed(0) + " N", shX - 90, ay - 12);
  }
}

function tick(ts) {
  if (PLAYING && CURRENT_EP && CURRENT_EP.frames && CURRENT_EP.frames.length > 1) {
    const hz = Math.max(10, CURRENT_EP.hz || 50);
    if (PLAY_ORIGIN_MS === null) {
      PLAY_ORIGIN_MS = ts;
      PLAY_ORIGIN_FRAME = FRAME_IDX;
    }
    const elapsedFrames = Math.floor(((ts - PLAY_ORIGIN_MS) * hz) / 1000.0);
    const nextIdx = (PLAY_ORIGIN_FRAME + Math.max(0, elapsedFrames)) % CURRENT_EP.frames.length;
    if (nextIdx !== FRAME_IDX) {
      FRAME_IDX = nextIdx;
      renderCurrentFrame();
    }
  }
  requestAnimationFrame(tick);
}

for (const id of ["box_mass_kg", "box_width_m", "table_height_m", "carry_distance_m", "friction_mu", "push_impulse_n", "push_at_s"]) {
  document.getElementById(id).addEventListener("input", syncLabels);
}
document.getElementById("robot_profile").addEventListener("change", () => {
  const prof = PROFILES[document.getElementById("robot_profile").value];
  if (prof) {
    document.getElementById("table_height_m").value = String(prof.default_table_height_m);
    syncLabels();
  }
  runSimulation();
});
document.getElementById("scrubber").addEventListener("input", (e) => {
  PLAYING = false;
  document.getElementById("btn_play").textContent = "Play";
  const parsed = Number(e.target.value);
  FRAME_IDX = Number.isFinite(parsed) ? Math.max(0, Math.floor(parsed)) : 0;
  resetPlayClock();
  renderCurrentFrame();
});
document.getElementById("btn_run").addEventListener("click", runSimulation);
document.getElementById("btn_push").addEventListener("click", () => {
  document.getElementById("push_impulse_n").value = "160";
  syncLabels();
  runSimulation();
});
document.getElementById("btn_bench").addEventListener("click", runBenchmark);
document.getElementById("btn_play").addEventListener("click", () => {
  PLAYING = !PLAYING;
  if (PLAYING) resetPlayClock();
  document.getElementById("btn_play").textContent = PLAYING ? "Pause" : "Play";
});
document.getElementById("btn_abort").addEventListener("click", triggerSafeAbort);
document.getElementById("btn_replay").addEventListener("click", () => {
  if (!CURRENT_EP) return;
  downloadBlob(CURRENT_EP.robot_profile + "_box_replay.json", JSON.stringify(CURRENT_EP.replay, null, 2) + "\n", "application/json");
});
document.getElementById("btn_mjcf").addEventListener("click", async () => {
  try {
    const res = await apiPost("/api/export-mjcf", readParams());
    downloadBlob(res.filename, res.xml, "application/xml");
  } catch (err) {
    document.getElementById("status_text").textContent = "MJCF export error: " + err.message;
  }
});
window.addEventListener("keydown", (e) => {
  if (e.code === "Space" && e.target.tagName !== "INPUT" && e.target.tagName !== "SELECT") {
    e.preventDefault();
    triggerSafeAbort();
  }
});

syncLabels();
runSimulation();
requestAnimationFrame(tick);
</script>
</body>
</html>
"""
