import math
import re
import threading
import time
from collections import deque
from typing import Any, Deque, Dict, List, Optional, Tuple

import serial
import serial.tools.list_ports

# DexArm physical safety limits (from DexArm.urdf & Rotrics Studio)
MIN_RADIUS_MM = 135.0
MAX_RADIUS_MM = 370.0
MAX_BASE_ANGLE_DEG = 110.0
MIN_Z_MM = -120.0
MAX_Z_MM = 170.0


def validate_workspace_target(x: float, y: float, z: float) -> Tuple[float, float, float]:
    """Validates and clamps Z within safe limits; raises ValueError if XY is outside DexArm's safe reach."""
    r = math.hypot(x, y)
    if r < MIN_RADIUS_MM or r > MAX_RADIUS_MM:
        raise ValueError(
            f"Target ({x:.1f}, {y:.1f}) radius {r:.1f}mm is outside safe DexArm reach [{MIN_RADIUS_MM}..{MAX_RADIUS_MM}mm]"
        )
    angle_deg = abs(math.degrees(math.atan2(x, y)))
    if angle_deg > MAX_BASE_ANGLE_DEG:
        raise ValueError(
            f"Target ({x:.1f}, {y:.1f}) angle {angle_deg:.1f}° exceeds safe ±{MAX_BASE_ANGLE_DEG}° limit"
        )
    safe_z = max(MIN_Z_MM, min(MAX_Z_MM, z))
    return round(x, 2), round(y, 2), round(safe_z, 2)


def compute_ik_theta(x: float, y: float, z: float) -> Dict[str, float]:
    """
    Exact inverse kinematics matched to DexArm.urdf joint geometry:
      - Shoulder B_Rot->In_1 at (r0=20mm, z0=130mm)
      - Upper arm In_1->Join vector (11.2, 150.0)mm -> L1=150.42mm, phi1=4.27 deg
      - Forearm In_2->EE vector (138.0, -58.0)mm -> L2=149.69mm, phi2=22.80 deg below horiz
      - Soft gripper tip overhang from EE: r_tool=110mm, z_tool=-75mm
      - DexArm Home (0, 300, 0) corresponds to tip height ~165mm above base table (Z=0)
    """
    a_rad = math.atan2(-x, max(y, 1.0))
    r_tip = math.hypot(x, y)

    # EE target relative to shoulder pivot (r0=20, z0=130)
    dr = max(45.0, min(r_tip - 130.0, 290.0))
    dz = max(-90.0, min((165.0 + z + 75.0) - 130.0, 240.0))

    L1 = 150.418
    phi1 = math.atan2(11.2, 150.0)
    L2 = 149.693
    phi2 = math.atan2(58.0, 138.0)

    d = max(40.0, min(math.hypot(dr, dz), L1 + L2 - 1.5))
    alpha = math.atan2(dz, dr)
    cos_beta = max(-1.0, min(1.0, (L1 * L1 + d * d - L2 * L2) / (2.0 * L1 * d)))
    beta = math.acos(cos_beta)

    theta1_horiz = alpha + beta
    b_rad = max(0.0, min((math.pi / 2.0 - phi1) - theta1_horiz, 1.57))

    # Recompute exact Join -> EE vector from clamped b_rad
    dr_j = L1 * math.cos((math.pi / 2.0 - phi1) - b_rad)
    dz_j = L1 * math.sin((math.pi / 2.0 - phi1) - b_rad)
    theta2_horiz = math.atan2(dz - dz_j, dr - dr_j)
    c_rad = max(-0.6, min(-phi2 - theta2_horiz, 1.2))

    return {
        "a": round(math.degrees(a_rad), 2),
        "b": round(math.degrees(b_rad), 2),
        "c": round(math.degrees(c_rad), 2),
    }


class DexArmController:
    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._estop_event = threading.Event()
        self._ser: Optional[serial.Serial] = None
        self.connected = False
        self.simulated = False
        self.estopped = False
        self.port = ""
        self.baud = 115200
        self.is_homed = False
        self.module_type = "rotary soft gripper"
        self.gripper_state = "neutral"  # release | pick | neutral | off
        self.wrist_angle = 0.0
        self.work_height = 0.0
        self.position: Dict[str, float] = {
            "x": 0.0,
            "y": 300.0,
            "z": 0.0,
            "e": 0.0,
            **compute_ik_theta(0.0, 300.0, 0.0),
        }
        self._logs: Deque[Dict[str, Any]] = deque(maxlen=300)

    def _log(self, direction: str, text: str) -> None:
        self._logs.append({
            "ts": round(time.time(), 3),
            "dir": direction,
            "text": text.strip(),
        })

    def get_logs(self, limit: int = 100) -> List[Dict[str, Any]]:
        return list(self._logs)[-limit:]

    @staticmethod
    def list_ports() -> List[Dict[str, str]]:
        seen = set()
        ports: List[Dict[str, str]] = []
        for p in serial.tools.list_ports.comports(include_links=True):
            seen.add(p.device)
            ports.append({
                "device": p.device,
                "description": p.description or p.device,
                "hwid": p.hwid or "",
            })
        # Windows Registry fallback for any virtual/USB serial ports not returned by SetupAPI
        try:
            import winreg
            key = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DEVICEMAP\SERIALCOMM")
            i = 0
            while True:
                try:
                    name, val, _ = winreg.EnumValue(key, i)
                    dev = str(val)
                    if dev not in seen:
                        seen.add(dev)
                        ports.append({
                            "device": dev,
                            "description": f"{dev} ({name.split('\\\\')[-1]})",
                            "hwid": "",
                        })
                    i += 1
                except OSError:
                    break
            winreg.CloseKey(key)
        except Exception:
            pass

        def _port_sort_key(item: Dict[str, str]) -> Tuple[int, str]:
            m = re.search(r"(\d+)$", item["device"])
            return (int(m.group(1)) if m else 9999, item["device"])

        ports.sort(key=_port_sort_key)
        return ports

    def connect(self, port: str, baud: int = 115200, simulate: bool = False) -> Dict[str, Any]:
        with self._lock:
            self.disconnect()
            self._estop_event.clear()
            self.estopped = False
            if simulate or port.upper() == "SIM":
                self.simulated = True
                self.connected = True
                self.port = "SIM"
                self.baud = baud
                self.is_homed = True
                self._log("SYS", "Connected to DexArm Simulator (virtual COM)")
                self.set_module_type("rotary soft gripper")
                return self.status()

            ser = serial.Serial(port, baud, timeout=0.5, write_timeout=1.5)
            time.sleep(1.5)
            # Drain Marlin startup banner
            while ser.in_waiting:
                banner = ser.readline().decode("utf-8", errors="ignore").strip()
                if banner:
                    self._log("RX", banner)
            ser.reset_input_buffer()
            self._ser = ser
            self.simulated = False
            self.connected = True
            self.port = port
            self.baud = baud
            self._log("SYS", f"Connected to {port} @ {baud}")
            return self.status()

    def disconnect(self) -> Dict[str, Any]:
        with self._lock:
            if self._ser is not None:
                try:
                    self._ser.close()
                except Exception:
                    pass
                self._ser = None
            if self.connected:
                self._log("SYS", f"Disconnected from {self.port}")
            self.connected = False
            self.simulated = False
            self.port = ""
            return self.status()

    def send_raw(self, cmd: str, wait: bool = True, timeout: float = 8.0) -> List[str]:
        cmd = cmd.strip()
        if not cmd:
            return []
        if self._estop_event.is_set() and not cmd.upper().startswith(("M1112", "M410", "M1003")):
            raise RuntimeError("E-STOP active — click Home or reconnect to clear")

        with self._lock:
            if not self.connected:
                raise RuntimeError("DexArm is not connected")
            self._log("TX", cmd)

            if self.simulated:
                lines = self._simulate_cmd(cmd)
                for line in lines:
                    self._log("RX", line)
                return lines

            assert self._ser is not None
            self._ser.reset_input_buffer()
            self._ser.write((cmd + "\r\n").encode("utf-8"))
            self._ser.flush()
            if not wait:
                return ["sent"]

            responses: List[str] = []
            deadline = time.time() + timeout
            while time.time() < deadline:
                if self._estop_event.is_set():
                    raise RuntimeError("Aborted by E-STOP")
                raw = self._ser.readline().decode("utf-8", errors="ignore").strip()
                if raw:
                    responses.append(raw)
                    self._log("RX", raw)
                    lower = raw.lower()
                    if "ok" in lower:
                        break
                    if "error" in lower or "alarm" in lower:
                        raise RuntimeError(f"DexArm firmware error: {raw}")
            return responses

    def _simulate_cmd(self, cmd: str) -> List[str]:
        upper = cmd.upper()
        if upper.startswith("M1112"):
            self.position["x"] = 0.0
            self.position["y"] = 300.0
            self.position["z"] = 0.0
            self.position.update(compute_ik_theta(0.0, 300.0, 0.0))
            self.is_homed = True
            time.sleep(0.12)
            return ["ok"]
        if upper.startswith("G0") or upper.startswith("G1"):
            nx, ny, nz = self.position["x"], self.position["y"], self.position["z"]
            mx = re.search(r"X([-+]?\d*\.?\d+)", upper)
            my = re.search(r"Y([-+]?\d*\.?\d+)", upper)
            mz = re.search(r"Z([-+]?\d*\.?\d+)", upper)
            if mx:
                nx = float(mx.group(1))
            if my:
                ny = float(my.group(1))
            if mz:
                nz = float(mz.group(1))
            nx, ny, nz = validate_workspace_target(nx, ny, nz)
            self.position["x"] = nx
            self.position["y"] = ny
            self.position["z"] = nz
            self.position.update(compute_ik_theta(nx, ny, nz))
            time.sleep(0.06)
            return ["ok"]
        if upper.startswith("M1000"):
            self.gripper_state = "release"
            return ["ok"]
        if upper.startswith("M1001"):
            self.gripper_state = "pick"
            return ["ok"]
        if upper.startswith("M1002"):
            self.gripper_state = "neutral"
            return ["ok"]
        if upper.startswith("M1003"):
            self.gripper_state = "off"
            return ["ok"]
        if upper.startswith("M2101"):
            mr = re.search(r"R([-+]?\d*\.?\d+)", upper)
            mp = re.search(r"P([-+]?\d*\.?\d+)", upper)
            if mr:
                self.wrist_angle = (self.wrist_angle + float(mr.group(1))) % 360.0
            elif mp:
                self.wrist_angle = float(mp.group(1)) % 360.0
            return ["ok"]
        if upper.startswith("M114"):
            p = self.position
            return [
                f"X:{p['x']:.2f} Y:{p['y']:.2f} Z:{p['z']:.2f} E:{p['e']:.2f}",
                f"DEXARM Theta: A{p['a']:.2f} B{p['b']:.2f} C{p['c']:.2f}",
                "ok",
            ]
        return ["ok"]

    def home(self) -> Dict[str, Any]:
        self._estop_event.clear()
        self.estopped = False
        self.send_raw("M1112", timeout=12.0)
        self.send_raw("G90")
        self.set_module_type(self.module_type)
        self.is_homed = True
        return self.refresh_position()

    def set_module_type(self, module_type: str) -> None:
        mapping = {
            "pen holder": "M888 P0",
            "laser": "M888 P1",
            "air picker": "M888 P2",
            "soft gripper": "M888 P2",
            "3d printing": "M888 P3",
            "rotary air picker": "M888 P6",
            "rotary soft gripper": "M888 P6",
        }
        key = module_type.lower().strip()
        cmd = mapping.get(key, "M888 P6")
        self.module_type = key if key in mapping else "rotary soft gripper"
        self.send_raw(cmd)
        if "rotary" in self.module_type:
            self.send_raw("M2100")

    def rotary_init(self) -> None:
        self.send_raw("M2100")
        self.wrist_angle = 0.0

    def wait_for_motion(self, timeout: float = 12.0) -> None:
        """Waits until Marlin finishes all queued physical moves (M400)."""
        if not self.simulated:
            self.send_raw("M400", timeout=timeout)

    def move_to(
        self,
        x: Optional[float] = None,
        y: Optional[float] = None,
        z: Optional[float] = None,
        feedrate: int = 2000,
        mode: str = "G0",
        wait_finish: bool = False,
    ) -> Dict[str, Any]:
        tx = self.position["x"] if x is None else float(x)
        ty = self.position["y"] if y is None else float(y)
        tz = self.position["z"] if z is None else float(z)
        tx, ty, tz = validate_workspace_target(tx, ty, tz)

        parts = [mode.upper(), f"F{int(feedrate)}"]
        if x is not None:
            parts.append(f"X{tx}")
        if y is not None:
            parts.append(f"Y{ty}")
        if z is not None:
            parts.append(f"Z{tz}")
        self.send_raw(" ".join(parts), timeout=8.0)

        if wait_finish:
            self.wait_for_motion(timeout=12.0)

        if not self.simulated:
            self.position["x"] = tx
            self.position["y"] = ty
            self.position["z"] = tz
            self.position.update(compute_ik_theta(tx, ty, tz))
        return self.position

    def jog(self, axis: str, delta: float, feedrate: int = 2000) -> Dict[str, Any]:
        axis = axis.upper().strip()
        if axis not in ("X", "Y", "Z", "E"):
            raise ValueError(f"Invalid axis: {axis}")
        nx = self.position["x"] + (delta if axis == "X" else 0.0)
        ny = self.position["y"] + (delta if axis == "Y" else 0.0)
        nz = self.position["z"] + (delta if axis == "Z" else 0.0)
        if axis in ("X", "Y", "Z"):
            validate_workspace_target(nx, ny, nz)

        if self.simulated:
            self.position[axis.lower()] = round(self.position[axis.lower()] + delta, 2)
            self.position.update(
                compute_ik_theta(self.position["x"], self.position["y"], self.position["z"])
            )
            self._log("TX", f"G91 -> G0 {axis}{delta} F{feedrate} -> G90")
            return self.position

        self.send_raw("G91")
        self.send_raw(f"G0 {axis}{round(float(delta), 2)} F{int(feedrate)}")
        self.send_raw("G90")
        return self.refresh_position()

    def refresh_position(self) -> Dict[str, Any]:
        lines = self.send_raw("M114", timeout=3.0)
        for line in lines:
            if "X:" in line and "Y:" in line and "Z:" in line:
                nums = re.findall(r"[-+]?\d*\.\d+|\d+", line)
                if len(nums) >= 4:
                    self.position["x"] = float(nums[0])
                    self.position["y"] = float(nums[1])
                    self.position["z"] = float(nums[2])
                    self.position["e"] = float(nums[3])
            if "DEXARM Theta" in line:
                nums = re.findall(r"[-+]?\d*\.\d+|\d+", line)
                if len(nums) >= 3:
                    self.position["a"] = float(nums[0])
                    self.position["b"] = float(nums[1])
                    self.position["c"] = float(nums[2])
        if not any("DEXARM Theta" in l for l in lines):
            self.position.update(
                compute_ik_theta(self.position["x"], self.position["y"], self.position["z"])
            )
        return self.position

    def soft_gripper(self, action: str) -> str:
        """
        Rotary Soft Gripper G-codes (verified from pydexarm & Rotrics Studio):
          release -> M1000 (wide-open soft gripper)
          pick    -> M1001 (close/grip soft gripper)
          neutral -> M1002 (neutral/vent state)
          off     -> M1003 (stop/pump off)
        """
        act = action.lower().strip()
        cmd_map = {
            "release": "M1000",
            "open": "M1000",
            "pick": "M1001",
            "grip": "M1001",
            "close": "M1001",
            "neutral": "M1002",
            "off": "M1003",
            "stop": "M1003",
        }
        if act not in cmd_map:
            raise ValueError(f"Unknown soft gripper action: {action}")
        self.send_raw(cmd_map[act])
        self.gripper_state = (
            "release"
            if act in ("release", "open")
            else "pick"
            if act in ("pick", "grip", "close")
            else act
        )
        return self.gripper_state

    def rotary_wrist(self, mode: str, value: float, clockwise: bool = True) -> float:
        mode = mode.lower().strip()
        sign = "" if clockwise else "-"
        if mode == "relative":
            self.send_raw(f"M2101 R{sign}{abs(value)}")
            if not self.simulated:
                self.wrist_angle = (self.wrist_angle + (value if clockwise else -value)) % 360.0
        elif mode == "absolute":
            self.send_raw(f"M2101 P{value}")
            if not self.simulated:
                self.wrist_angle = value % 360.0
        elif mode == "continuous":
            self.send_raw(f"M2101 S{sign}{abs(value)}")
        return self.wrist_angle

    def set_work_height(self) -> float:
        self.work_height = self.position["z"]
        return self.work_height

    def go_work_height(self) -> Dict[str, Any]:
        return self.move_to(z=self.work_height, feedrate=2000)

    def emergency_stop(self) -> None:
        """Immediate non-blocking E-STOP: aborts any motion/wait and cuts pump."""
        self._estop_event.set()
        self.estopped = True
        self._log("SYS", "E-STOP TRIGGERED (M410 + M1003)")
        if self._ser is not None:
            try:
                self._ser.write(b"M410\r\nM1003\r\n")
                self._ser.flush()
            except Exception:
                pass
        self.gripper_state = "off"

    def status(self) -> Dict[str, Any]:
        return {
            "connected": self.connected,
            "simulated": self.simulated,
            "estopped": self.estopped,
            "port": self.port,
            "baud": self.baud,
            "is_homed": self.is_homed,
            "module_type": self.module_type,
            "gripper_state": self.gripper_state,
            "wrist_angle": self.wrist_angle,
            "work_height": self.work_height,
            "position": dict(self.position),
        }
