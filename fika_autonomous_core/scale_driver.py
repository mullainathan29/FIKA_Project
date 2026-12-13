"""
FIKA Workcell - ESP32 Weight Scale Driver with Simulated Fallback

Interfaces with the precision coffee scale (Scale_FikaRobot):
- Auto-detects ESP32-C6 / Arduino / USB serial scale on /dev/ttyACM* or /dev/ttyUSB*.
- Protocol: 115200 baud, 8N1, continuous stream at ~5 Hz ("<weight> g\n").
- Interactive serial commands:
    't\n'     -> Tare (zero reading on hardware and software)
    'c<g>\n'  -> Calibrate with known weight (e.g. "c500\n")
    'r\n'     -> Request raw ADC counts ("brut = <counts>\n")
- Thread-safe, non-blocking asynchronous reading.
- Seamless fallback to simulated mass tracking when physical hardware is offline.
"""

import glob
import logging
import os
import re
import threading
import time
from typing import Optional, Tuple

try:
    import serial
    HAS_SERIAL = True
except ImportError:
    HAS_SERIAL = False

# Regex for Scale_FikaRobot ESP32 output format
MATCH_SCALE_G = re.compile(r"^\s*([-+]?\d+(?:\.\d+)?)\s*g\b", re.IGNORECASE)
MATCH_RAW_ADC = re.compile(r"^\s*brut\s*=\s*([-+]?\d+)", re.IGNORECASE)

# Calibrated physical tare weight of the empty coffee kettle on the scale
EMPTY_KETTLE_MASS_G = 620.0


class ScaleDriver:
    """Reads live mass from ESP32 serial scale or simulates weight during pouring."""

    def __init__(self, port: Optional[str] = None, baudrate: int = 115200, timeout: float = 0.5, dummy_mode: bool = True):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout

        self.empty_kettle_mass_g = EMPTY_KETTLE_MASS_G
        # Remaining coffee liquid mass in grams (persists across multiple orders)
        self.coffee_mass_g = 500.0
        self.live_mass_g = self.empty_kettle_mass_g + self.coffee_mass_g
        self.hw_mass_g: Optional[float] = None
        self.tare_offset_g = 0.0
        self.dummy_mode = dummy_mode  # True allows smooth dry-run simulation even on real hardware
        self.connected = False
        self.active_port: Optional[str] = None
        self.last_read_time: float = time.time()
        self.last_raw_adc: Optional[int] = None
        self.last_line: str = ""
        self.last_status: str = "Initialized"

        # Virtual scale simulation parameters
        self.sampling_rate_hz = 50.0
        self.noise_std_g = 0.25
        self.is_pouring_active = False
        self.recent_readings: list[float] = [self.live_mass_g] * 5

        # Failure injection flags
        self.fail_communication = False
        self.fail_unstable = False
        self.fail_invalid = False

        self._lock = threading.RLock()
        self._running = True
        self._serial_obj: Optional[serial.Serial] = None

        self._thread = threading.Thread(target=self._worker, daemon=True)
        self._thread.start()

    def _find_port(self) -> Optional[str]:
        """Finds the active scale USB serial port (probes for actual data stream)."""
        if self.port and glob.glob(self.port):
            return self.port

        candidates = (
            sorted(glob.glob("/dev/ttyACM*")) +
            sorted(glob.glob("/dev/ttyUSB*")) +
            sorted(glob.glob("/dev/serial/by-id/*"))
        )
        candidates = [os.path.realpath(c) for c in candidates if os.path.exists(c)]
        unique_candidates = list(dict.fromkeys(candidates))

        if not unique_candidates:
            return None

        if len(unique_candidates) == 1:
            return unique_candidates[0]

        # Dual-port ESP32 boards (e.g. /dev/ttyACM0 JTAG + /dev/ttyACM1 CDC UART):
        # Probe each port with a brief 0.5s check to identify which port streams scale data
        for p in unique_candidates:
            try:
                s = serial.Serial(p, self.baudrate, timeout=0.3, rtscts=False, dsrdtr=False)
                t_end = time.time() + 0.5
                while time.time() < t_end:
                    line = s.readline().decode("utf-8", errors="ignore").strip()
                    if MATCH_SCALE_G.match(line) or "FikaRobot" in line or "Tare" in line:
                        s.close()
                        return p
                s.close()
            except Exception:
                pass

        # Fallback preference for ESP32-C6 CDC UART (/dev/ttyACM1)
        if "/dev/ttyACM1" in unique_candidates:
            return "/dev/ttyACM1"
        return unique_candidates[0]

    def _worker(self):
        """Background thread continuously reading from serial port or polling for device."""
        while self._running:
            if not HAS_SERIAL:
                time.sleep(1.0)
                continue

            target_port = self._find_port()
            if not target_port:
                with self._lock:
                    self.connected = False
                    self.active_port = None
                time.sleep(0.8)
                continue

            try:
                self._serial_obj = serial.Serial(
                    target_port,
                    self.baudrate,
                    timeout=self.timeout,
                    rtscts=False,
                    dsrdtr=False,
                )
                with self._lock:
                    self.connected = True
                    self.active_port = target_port
                    self.last_status = f"Connected on {target_port}"
                logging.info(f"[ScaleDriver] Connected to physical ESP32 scale on {target_port}")

                while self._running and self._serial_obj and self._serial_obj.is_open:
                    try:
                        raw_bytes = self._serial_obj.readline()
                    except Exception as e:
                        logging.warning(f"[ScaleDriver] Serial read error on {target_port}: {e}")
                        break

                    if not raw_bytes:
                        continue

                    line = raw_bytes.decode("utf-8", errors="ignore").strip()
                    if not line:
                        continue

                    with self._lock:
                        self.last_line = line

                    # Check for weight measurement (e.g. "120.5 g", "0.0 g", "850.2 g")
                    mg = MATCH_SCALE_G.match(line)
                    if mg:
                        val = float(mg.group(1))
                        if abs(val) < 0.2:
                            val = 0.0
                        with self._lock:
                            self.hw_mass_g = val
                            if not self.dummy_mode:
                                self.live_mass_g = val
                            self.last_read_time = time.time()
                            self.last_status = f"Reading: {val:.1f} g"
                        continue

                    # Check for raw ADC counts (e.g. "brut = 842100")
                    mr = MATCH_RAW_ADC.match(line)
                    if mr:
                        raw_adc = int(mr.group(1))
                        with self._lock:
                            self.last_raw_adc = raw_adc
                            self.last_status = f"Raw ADC: {raw_adc}"
                        continue

                    # Check for firmware status notifications
                    if "Tare OK" in line:
                        with self._lock:
                            self.last_status = "Tare OK"
                        logging.info("[ScaleDriver] ESP32 Tare confirmed.")
                    elif "Calibration OK" in line:
                        with self._lock:
                            self.last_status = line
                        logging.info(f"[ScaleDriver] ESP32 Calibration confirmed: {line}")
                    elif "HX711 introuvable" in line:
                        with self._lock:
                            self.last_status = "Error: HX711 sensor not responding on ESP32"
                        logging.error("[ScaleDriver] ESP32 reports HX711 not found! Check wiring: DT=GPIO18, SCK=GPIO19.")

            except PermissionError as pe:
                with self._lock:
                    self.connected = False
                    self.active_port = target_port
                    self.last_status = f"Permission denied on {target_port} (run: sudo chmod 666 {target_port})"
                logging.warning(f"[ScaleDriver] Permission denied on {target_port}. Run: sudo chmod 666 {target_port}")
                time.sleep(2.0)
            except Exception as e:
                with self._lock:
                    self.connected = False
                    self.active_port = None
                    self.last_status = f"Connection error: {e}"
                time.sleep(1.0)
            finally:
                with self._lock:
                    self.connected = False
                    self.active_port = None
                if self._serial_obj:
                    try:
                        self._serial_obj.close()
                    except Exception:
                        pass
                    self._serial_obj = None
                time.sleep(1.0)

    def inject_failure(self, failure_type: str, enabled: bool = True):
        """Configures failure injection for robust scale simulation testing."""
        if failure_type == "communication_failure":
            self.fail_communication = enabled
        elif failure_type == "unstable_readings":
            self.fail_unstable = enabled
        elif failure_type == "invalid_weight":
            self.fail_invalid = enabled
        logging.warning(f"[ScaleDriver] Failure injection: {failure_type} = {enabled}")

    def clear_all_failures(self):
        self.fail_communication = False
        self.fail_unstable = False
        self.fail_invalid = False
        logging.info("[ScaleDriver] All scale failure injections cleared.")

    def refill_kettle(self, coffee_g: float = 500.0):
        """Refills the simulated kettle with fresh coffee liquid."""
        with self._lock:
            self.coffee_mass_g = max(0.0, float(coffee_g))
            self.live_mass_g = self.empty_kettle_mass_g + self.coffee_mass_g
            self.tare_offset_g = 0.0
            logging.info(f"[ScaleDriver] Refilled kettle: Coffee={self.coffee_mass_g:.1f}g, Gross={self.live_mass_g:.1f}g")

    def check_kettle_has_coffee(self, required_dose_g: float) -> Tuple[bool, str]:
        """Verifies if sufficient coffee liquid remains in kettle for the requested dose."""
        with self._lock:
            net = self.read_net_coffee_g()
            if net < required_dose_g:
                return False, f"Insufficient coffee in kettle: {net:.1f}g remaining, but order requires {required_dose_g:.1f}g. Please refill kettle."
            return True, f"Kettle has sufficient coffee ({net:.1f}g >= {required_dose_g:.1f}g)"

    def read_mass_g(self) -> float:
        """Returns the current gross mass in grams, including sensor noise and failure injection."""
        with self._lock:
            if self.fail_communication:
                return 0.0
            if self.fail_invalid:
                return -999.0
            if self.fail_unstable:
                import random
                return max(0.0, self.live_mass_g + random.uniform(-45.0, 45.0))

            if not self.dummy_mode and self.connected and self.hw_mass_g is not None:
                return max(0.0, round(float(self.hw_mass_g) - self.tare_offset_g, 1))

            base = max(0.0, float(self.live_mass_g) - self.tare_offset_g)
            # Add subtle realistic sensor noise (0.15g std dev) only when simulating offline
            if not self.connected and getattr(self, "dummy_mode", False) and base > 10.0:
                import random
                noise = random.gauss(0.0, 0.15)
                return max(0.0, round(base + noise, 1))
            return max(0.0, round(base, 1))

    def read_net_coffee_g(self) -> float:
        """
        Returns the remaining coffee liquid mass in grams.
        Calculated as gross scale reading minus the calibrated empty kettle weight (620.0 g).
        """
        with self._lock:
            gross = self.read_mass_g()
            return max(0.0, gross - self.empty_kettle_mass_g)

    def read_raw_mass_g(self) -> float:
        """Returns un-tared mass in grams directly as reported by the scale."""
        with self._lock:
            return self.live_mass_g

    def tare(self):
        """Zeroes the scale reading."""
        with self._lock:
            self.tare_offset_g = 0.0
            if self._serial_obj and self._serial_obj.is_open:
                try:
                    self._serial_obj.write(b"t\n")
                    self._serial_obj.flush()
                    logging.info("[ScaleDriver] Dispatched hardware tare command ('t') to ESP32")
                except Exception as e:
                    logging.warning(f"[ScaleDriver] Failed to send tare to ESP32: {e}")
                    self.tare_offset_g = self.live_mass_g
            else:
                self.tare_offset_g = self.live_mass_g
        logging.info("[ScaleDriver] Tared scale at current reading.")

    def calibrate(self, known_grams: float) -> bool:
        """Sends calibration command ('c<grams>\\n') to ESP32-C6 scale firmware."""
        if known_grams <= 0:
            logging.warning(f"[ScaleDriver] Invalid calibration mass: {known_grams}")
            return False
        with self._lock:
            if self._serial_obj and self._serial_obj.is_open:
                try:
                    cmd = f"c{known_grams:.2f}\n".encode("utf-8")
                    self._serial_obj.write(cmd)
                    self._serial_obj.flush()
                    logging.info(f"[ScaleDriver] Dispatched calibration command ('{cmd.decode().strip()}') to ESP32")
                    return True
                except Exception as e:
                    logging.warning(f"[ScaleDriver] Failed to send calibrate to ESP32: {e}")
                    return False
        return False

    def request_raw(self) -> bool:
        """Requests raw HX711 ADC counts ('r\\n') from ESP32-C6 scale firmware."""
        with self._lock:
            if self._serial_obj and self._serial_obj.is_open:
                try:
                    self._serial_obj.write(b"r\n")
                    self._serial_obj.flush()
                    return True
                except Exception as e:
                    logging.warning(f"[ScaleDriver] Failed to request raw ADC from ESP32: {e}")
                    return False
        return False

    def reset_simulated_mass(self, coffee_g: float = 500.0):
        """Sets coffee contents if kettle is empty; maintains remaining if already loaded."""
        with self._lock:
            if self.coffee_mass_g <= 0.0:
                self.coffee_mass_g = max(0.0, coffee_g)
            self.live_mass_g = self.empty_kettle_mass_g + self.coffee_mass_g
            self.tare_offset_g = 0.0

    def simulate_pour(self, dose_g: float, duration_s: float):
        """Simulates progressive liquid transfer during pouring, reducing remaining coffee."""
        def _sim():
            self.is_pouring_active = True
            steps = max(10, int(duration_s / 0.1))
            dt = duration_s / float(steps)
            d_mass = dose_g / float(steps)
            for _ in range(steps):
                with self._lock:
                    self.coffee_mass_g = max(0.0, self.coffee_mass_g - d_mass)
                    self.live_mass_g = self.empty_kettle_mass_g + self.coffee_mass_g
                time.sleep(dt)
            self.is_pouring_active = False

        threading.Thread(target=_sim, daemon=True).start()

    def get_status(self) -> dict:
        """Returns structured diagnostic dictionary."""
        with self._lock:
            current_net = max(0.0, self.live_mass_g - self.tare_offset_g)
            net_coffee = max(0.0, current_net - self.empty_kettle_mass_g)
            return {
                "connected": self.connected,
                "port": self.active_port,
                "live_mass_g": round(current_net, 1),
                "empty_kettle_mass_g": self.empty_kettle_mass_g,
                "net_coffee_g": round(net_coffee, 1),
                "raw_mass_g": round(self.live_mass_g, 1),
                "tare_offset_g": round(self.tare_offset_g, 1),
                "last_raw_adc": self.last_raw_adc,
                "last_read_age_s": round(time.time() - self.last_read_time, 2) if self.last_read_time > 0 else None,
                "last_line": self.last_line,
                "last_status": self.last_status,
            }

    def stop(self):
        self._running = False

