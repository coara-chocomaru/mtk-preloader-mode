from __future__ import annotations

import argparse
import struct
import sys
import time
from dataclasses import dataclass
from typing import Iterable, Protocol, Sequence

VID = 0x0E8D
PID = 0x2000
DEFAULT_BAUD = 115200

READY = b"READY"
DISCONNECT = b"DISCONNECT"
META_ACK_1 = b"ATEM0001"
META_ACK_2 = b"ATEM0002"
META_READY = b"ATEMATEX"
ADV_META_ACK = b"ATEMEVDX"
META_FORBIDDEN = b"METAFORB"
AT_UNKNOWN = b"AT+UNKONWN"
AT_OK = b"AT+OK"

META_PARAMETER_V1 = bytes.fromhex("040000000100000003000000")
META_PARAMETER_V2 = bytes.fromhex("06000000010000000300000001000000")


class Link(Protocol):
    name: str

    def read_chunk(self, size: int, timeout: float) -> bytes:
        ...

    def write(self, data: bytes) -> None:
        ...

    def close(self) -> None:
        ...


@dataclass(frozen=True)
class Mode:
    key: str
    title: str
    request: bytes
    response: bytes
    detail: str
    warning: str = ""


MODES = {
    "fastboot": Mode(
        "fastboot",
        "Fastboot",
        b"FASTBOOT",
        b"TOOBTSAF",
        "Preloader Fastboot mode request.",
    ),
    "meta": Mode(
        "meta",
        "META",
        b"METAMETA",
        META_READY,
        "META request with the 12-byte and optional 16-byte parameter exchange, followed by DISCONNECT.",
    ),
    "advmeta": Mode(
        "advmeta",
        "Advanced META",
        b"ADVEMETA",
        ADV_META_ACK,
        "Advanced META request; ATEMEVDX is the completion acknowledgement.",
    ),
    "factory": Mode(
        "factory",
        "Factory",
        b"FACTFACT",
        b"TCAFTCAF",
        "Factory boot request.",
        "The factory environment may expose wipe, calibration, or provisioning functions.",
    ),
    "ate": Mode(
        "ate",
        "ATE Factory / Signalling Test",
        b"FACTORYM",
        b"MYROTCAF",
        "ATE factory/signalling-test boot request.",
        "The ATE/service environment may change production, calibration, or device settings.",
    ),
    "at-nboot": Mode(
        "at-nboot",
        "AT+NBOOT / Normal Boot",
        b"AT+NBOOT",
        AT_OK,
        "AT+NBOOT normal-boot request. AT+OK is observed in the image but is optional because its response timing and semantics are not independently established.",
    ),
}

ALIASES = {
    "fb": "fastboot",
    "factory-menu": "factory",
    "fact": "factory",
    "advanced-meta": "advmeta",
    "emeta": "advmeta",
    "ate-factory": "ate",
    "normal": "at-nboot",
    "normal-boot": "at-nboot",
    "nboot": "at-nboot",
}

TOKEN_TO_MODE = {
    mode.request.decode("ascii").lower(): key
    for key, mode in MODES.items()
}


class ProtocolError(RuntimeError):
    pass


class DeviceForbidden(ProtocolError):
    pass


class CommandRejected(ProtocolError):
    pass


class BufferedLink:
    def __init__(self, link: Link) -> None:
        self.link = link
        self.pending = bytearray()

    def send(self, data: bytes, label: str) -> None:
        self.link.write(data)
        printable = data.decode("ascii", errors="backslashreplace")
        print(f"[TX] {label}: {printable!r} ({len(data)} bytes)")

    def wait_any(self, tokens: Sequence[bytes], timeout: float, label: str) -> bytes:
        if timeout <= 0:
            raise ValueError("Protocol timeout must be greater than zero.")
        valid_tokens = tuple(dict.fromkeys(token for token in tokens if token))
        if not valid_tokens:
            raise ValueError("At least one non-empty response token is required.")
        deadline = time.monotonic() + timeout
        while True:
            found = []
            for token in valid_tokens:
                pos = self.pending.find(token)
                if pos >= 0:
                    found.append((pos, -len(token), token))
            if found:
                pos, _, token = min(found)
                if pos:
                    noise = bytes(self.pending[:pos])
                    print(f"[RX] ignored preceding bytes: {noise.hex(' ')}")
                del self.pending[:pos + len(token)]
                print(f"[RX] {label}: {token.decode('ascii', errors='replace')!r}")
                return token
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(
                    "Timed out waiting for " + ", ".join(repr(token) for token in valid_tokens)
                )
            chunk = self.link.read_chunk(64, remaining)
            if chunk:
                self.pending.extend(chunk)
                if len(self.pending) > 8192:
                    del self.pending[:-2048]

    def wait_one(self, token: bytes, timeout: float, label: str) -> None:
        self.wait_any((token,), timeout, label)


class PySerialLink:
    def __init__(self, port_info: object, baudrate: int, read_timeout: float) -> None:
        try:
            import serial
        except ImportError as exc:
            raise RuntimeError(
                "pyserial is not installed; run: python -m pip install pyserial"
            ) from exc
        device = getattr(port_info, "device", None)
        if not device:
            raise RuntimeError("The selected serial port has no device path.")
        self.name = f"pyserial:{device}"
        self.port = serial.Serial(
            port=device,
            baudrate=baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=min(max(read_timeout, 0.01), 0.25),
            write_timeout=2.0,
            xonxoff=False,
            rtscts=False,
            dsrdtr=False,
        )

    def read_chunk(self, size: int, timeout: float) -> bytes:
        self.port.timeout = min(max(timeout, 0.01), 0.25)
        return bytes(self.port.read(size))

    def write(self, data: bytes) -> None:
        written = self.port.write(data)
        self.port.flush()
        if written != len(data):
            raise IOError(f"Incomplete serial write: {written}/{len(data)} bytes")

    def close(self) -> None:
        if self.port.is_open:
            self.port.close()


class PyUsbBulkLink:
    def __init__(
        self,
        device: object,
        interface_number: int,
        endpoint_in: object,
        endpoint_out: object,
        usb_core: object,
        usb_util: object,
        claimed_interfaces: Sequence[int],
        detached_interfaces: Sequence[int],
    ) -> None:
        self.device = device
        self.interface_number = interface_number
        self.endpoint_in = endpoint_in
        self.endpoint_out = endpoint_out
        self.usb_core = usb_core
        self.usb_util = usb_util
        self.claimed_interfaces = tuple(claimed_interfaces)
        self.detached_interfaces = tuple(detached_interfaces)
        self.name = f"pyusb:0x{VID:04X}:0x{PID:04X}/if{interface_number}"

    @classmethod
    def open_first(
        cls,
        baudrate: int,
        initialize_cdc: bool,
    ) -> "PyUsbBulkLink":
        try:
            import usb.core
            import usb.util
        except ImportError as exc:
            raise RuntimeError(
                "PyUSB is not installed; run: python -m pip install pyusb"
            ) from exc

        devices = list(usb.core.find(find_all=True, idVendor=VID, idProduct=PID) or [])
        if not devices:
            raise FileNotFoundError(f"USB device {VID:04X}:{PID:04X} not found")
        if len(devices) > 1:
            raise RuntimeError(
                f"Found {len(devices)} matching USB devices; leave only the target connected."
            )

        dev = devices[0]
        cfg = None
        try:
            cfg = dev.get_active_configuration()
        except usb.core.USBError:
            cfg = None
        if cfg is None:
            dev.set_configuration()
            cfg = dev.get_active_configuration()
        if cfg is None:
            raise RuntimeError("USB device has no active configuration")

        interfaces = list(cfg)
        comm_interface = None
        data_candidates = []
        fallback_candidates = []
        for intf in interfaces:
            bulk_in = None
            bulk_out = None
            for ep in intf:
                ep_type = usb.util.endpoint_type(ep.bmAttributes)
                if ep_type != usb.util.ENDPOINT_TYPE_BULK:
                    continue
                direction = usb.util.endpoint_direction(ep.bEndpointAddress)
                if direction == usb.util.ENDPOINT_IN:
                    bulk_in = ep
                elif direction == usb.util.ENDPOINT_OUT:
                    bulk_out = ep
            if int(getattr(intf, "bInterfaceClass", -1)) == 0x02 and int(
                getattr(intf, "bInterfaceSubClass", -1)
            ) == 0x02:
                comm_interface = intf
            if bulk_in is not None and bulk_out is not None:
                candidate = (intf, bulk_in, bulk_out)
                fallback_candidates.append(candidate)
                if int(getattr(intf, "bInterfaceClass", -1)) == 0x0A:
                    data_candidates.append(candidate)

        candidates = data_candidates or fallback_candidates
        if not candidates:
            raise RuntimeError("No interface with both bulk IN and bulk OUT endpoints was found")
        intf, ep_in, ep_out = candidates[0]
        interface_number = int(intf.bInterfaceNumber)
        comm_number = int(comm_interface.bInterfaceNumber) if comm_interface is not None else None
        interfaces_to_claim = [interface_number]
        if comm_number is not None and comm_number not in interfaces_to_claim:
            interfaces_to_claim.append(comm_number)

        detached = []
        claimed = []
        try:
            for number in interfaces_to_claim:
                try:
                    if dev.is_kernel_driver_active(number):
                        dev.detach_kernel_driver(number)
                        detached.append(number)
                except (NotImplementedError, AttributeError, usb.core.USBError):
                    pass
                usb.util.claim_interface(dev, number)
                claimed.append(number)

            link = cls(
                dev,
                interface_number,
                ep_in,
                ep_out,
                usb.core,
                usb.util,
                claimed,
                detached,
            )
            if initialize_cdc and comm_number is not None:
                line_coding = struct.pack("<IBBB", baudrate, 0, 0, 8)
                try:
                    dev.ctrl_transfer(0x21, 0x20, 0, comm_number, line_coding, timeout=1000)
                    dev.ctrl_transfer(0x21, 0x22, 0x01, comm_number, timeout=1000)
                    print(
                        f"[USB] CDC-ACM configured on interface {comm_number} at {baudrate} baud."
                    )
                except usb.core.USBError as exc:
                    print(f"[WARN] CDC-ACM control setup was not accepted: {exc}", file=sys.stderr)
            return link
        except Exception:
            for number in reversed(claimed):
                try:
                    usb.util.release_interface(dev, number)
                except Exception:
                    pass
            for number in reversed(detached):
                try:
                    dev.attach_kernel_driver(number)
                except Exception:
                    pass
            raise

    def read_chunk(self, size: int, timeout: float) -> bytes:
        packet_size = int(getattr(self.endpoint_in, "wMaxPacketSize", 64) or 64)
        read_size = max(1, min(max(size, packet_size), 4096))
        timeout_ms = max(1, int(timeout * 1000))
        try:
            return bytes(self.endpoint_in.read(read_size, timeout=timeout_ms))
        except self.usb_core.USBTimeoutError:
            return b""
        except self.usb_core.USBError as exc:
            message = str(exc).lower()
            if "timed out" in message or "timeout" in message:
                return b""
            raise

    def write(self, data: bytes) -> None:
        written = self.endpoint_out.write(data, timeout=2000)
        if int(written) != len(data):
            raise IOError(f"Incomplete USB write: {written}/{len(data)} bytes")

    def close(self) -> None:
        for number in reversed(self.claimed_interfaces):
            try:
                self.usb_util.release_interface(self.device, number)
            except Exception:
                pass
        for number in reversed(self.detached_interfaces):
            try:
                self.device.attach_kernel_driver(number)
            except Exception:
                pass
        try:
            self.usb_util.dispose_resources(self.device)
        except Exception:
            pass


def serial_module_available() -> bool:
    try:
        import serial.tools.list_ports
        return True
    except ImportError:
        return False


def matching_serial_ports() -> list[object]:
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    return [
        port
        for port in list_ports.comports()
        if getattr(port, "vid", None) == VID and getattr(port, "pid", None) == PID
    ]


def wait_for_link(
    transport: str,
    timeout: float,
    poll: float,
    baudrate: int,
    read_timeout: float,
    initialize_cdc: bool,
) -> Link:
    started = time.monotonic()
    usb_enabled = transport in ("auto", "usb")
    serial_enabled = transport in ("auto", "serial")
    usb_warning_shown = False

    if usb_enabled:
        try:
            import usb.core
            import usb.util
        except ImportError as exc:
            if transport == "usb":
                raise RuntimeError(
                    "PyUSB is required for --transport usb; install it with python -m pip install pyusb"
                ) from exc
            usb_enabled = False
            print("[WARN] PyUSB is unavailable; auto mode will check pyserial ports only.", file=sys.stderr)

    if serial_enabled and not serial_module_available():
        if transport == "serial":
            raise RuntimeError(
                "pyserial is required for --transport serial; install it with python -m pip install pyserial"
            )
        serial_enabled = False
        if not usb_enabled:
            raise RuntimeError("Neither PyUSB nor pyserial is installed.")

    print(f"[WAIT] MediaTek Preloader USB {VID:04X}:{PID:04X}")
    print("[INFO] Power the device off, then connect it in Preloader mode.")

    while True:
        if usb_enabled:
            try:
                return PyUsbBulkLink.open_first(baudrate, initialize_cdc)
            except FileNotFoundError:
                pass
            except Exception as exc:
                if transport == "usb":
                    raise
                if not usb_warning_shown:
                    print(f"[WARN] PyUSB could not claim the interface; trying serial: {exc}", file=sys.stderr)
                    usb_warning_shown = True
                usb_enabled = False

        if serial_enabled:
            ports = matching_serial_ports()
            if len(ports) == 1:
                return PySerialLink(ports[0], baudrate, read_timeout)
            if len(ports) > 1:
                names = ", ".join(str(getattr(port, "device", "?")) for port in ports)
                raise RuntimeError(f"Multiple matching serial ports found: {names}")

        if timeout and time.monotonic() - started >= timeout:
            raise TimeoutError(f"Preloader {VID:04X}:{PID:04X} was not detected before timeout")
        time.sleep(poll)


def choose_mode(requested: str) -> Mode:
    key = requested.strip().lower()
    key = TOKEN_TO_MODE.get(key, key)
    key = ALIASES.get(key, key)
    if key not in MODES:
        supported = ", ".join(mode.request.decode("ascii") for mode in MODES.values())
        raise ValueError(f"Unsupported mode: {requested}. Supported tokens: {supported}")
    return MODES[key]


def interactive_mode() -> Mode:
    choices = {str(number): key for number, key in enumerate(MODES, start=1)}
    print("\nSelect Preloader boot mode:")
    for number, key in choices.items():
        mode = MODES[key]
        print(f"  {number}. {mode.title:<30} [{mode.request.decode('ascii')}]")
    answer = input(f"Mode number (1-{len(choices)}, q to quit): ").strip().lower()
    if answer in ("q", "quit", "exit"):
        raise KeyboardInterrupt
    selected = choices.get(answer)
    if selected is None:
        raise ValueError(f"Select a number from 1 to {len(choices)}")
    return MODES[selected]


def print_modes() -> None:
    print("Mode requests identified for this Preloader image:")
    for mode in MODES.values():
        print(f"  {mode.key:<10} {mode.request.decode('ascii'):<12} -> {mode.response.decode('ascii')}")
        print(f"             {mode.detail}")
        if mode.warning:
            print(f"             WARNING: {mode.warning}")


def confirm_mode(mode: Mode, assume_yes: bool) -> None:
    print(f"\n[TARGET] {mode.title}")
    print(f"[REQUEST] {mode.request!r}")
    print(f"[DETAIL] {mode.detail}")
    if mode.warning:
        print(f"[WARNING] {mode.warning}")
    if assume_yes:
        return
    answer = input(f"Type {mode.key.upper()} to send this mode request: ").strip().upper()
    if answer != mode.key.upper():
        raise KeyboardInterrupt


def receive_expected(
    link: BufferedLink,
    timeout: float,
    tokens: Iterable[bytes],
    label: str,
) -> bytes:
    token_list = tuple(tokens)
    response = link.wait_any(token_list + (META_FORBIDDEN, AT_UNKNOWN), timeout, label)
    if response == META_FORBIDDEN:
        raise DeviceForbidden(
            "Preloader replied METAFORB. The request was stopped; the exact vendor-side reason is not established."
        )
    if response == AT_UNKNOWN:
        raise CommandRejected(
            "Preloader replied AT+UNKONWN: the command was not recognized or accepted."
        )
    return response


def request_disconnect(link: BufferedLink, label: str) -> None:
    link.send(DISCONNECT, f"{label} disconnect request")


def request_meta(link: BufferedLink, timeout: float) -> None:
    response = receive_expected(
        link,
        timeout,
        (META_ACK_1, META_READY),
        "META initial response",
    )

    if response == META_ACK_1:
        link.send(META_PARAMETER_V1, "META parameter block v1 (12 bytes)")
        response = receive_expected(
            link,
            timeout,
            (META_ACK_2, META_READY),
            "META parameter response",
        )
        if response == META_ACK_2:
            link.send(META_PARAMETER_V2, "META parameter block v2 (16 bytes)")
            receive_expected(
                link,
                timeout,
                (META_READY,),
                "META ready response",
            )

    request_disconnect(link, "META")


def request_advmeta(link: BufferedLink, timeout: float) -> None:
    receive_expected(
        link,
        timeout,
        (ADV_META_ACK,),
        "Advanced META acknowledgement",
    )


def request_simple_mode(link: BufferedLink, mode: Mode, timeout: float) -> bool:
    if mode.key == "at-nboot":
        try:
            receive_expected(
                link,
                timeout,
                (mode.response,),
                f"{mode.title} acknowledgement",
            )
        except TimeoutError:
            print("[WARN] No AT+OK acknowledgement was received; the normal-boot request was sent, but its acceptance could not be confirmed.")
            return False
        return True
    receive_expected(
        link,
        timeout,
        (mode.response,),
        f"{mode.title} acknowledgement",
    )
    return True


def run_mode(link: Link, mode: Mode, ready_timeout: float, response_timeout: float) -> None:
    channel = BufferedLink(link)
    channel.wait_one(READY, ready_timeout, "Preloader READY")
    channel.send(mode.request, f"{mode.title} request")

    if mode.key == "meta":
        request_meta(channel, response_timeout)
        acknowledged = True
    elif mode.key == "advmeta":
        request_advmeta(channel, response_timeout)
        acknowledged = True
    else:
        acknowledged = request_simple_mode(channel, mode, response_timeout)

    if acknowledged:
        print(f"\n[ACK] Preloader acknowledged the {mode.title} request.")
    else:
        print(f"\n[SENT] The {mode.title} request was transmitted; final acceptance is unconfirmed.")
    print("[INFO] Acknowledgement does not by itself prove final USB re-enumeration or successful destination-mode boot.")
    if mode.key == "fastboot":
        print("[NEXT] Check the new Fastboot USB interface with fastboot devices.")
    elif mode.key in ("meta", "advmeta"):
        print("[NEXT] Check for the META USB interface and use the matching target-side META tool.")
    elif mode.key in ("factory", "ate"):
        print("[NEXT] The device may reboot or re-enumerate into its factory/ATE environment.")
    elif acknowledged:
        print("[NEXT] The normal boot request was acknowledged; wait for the normal boot USB state.")
    else:
        print("[NEXT] Watch for the Preloader USB interface to disappear and the normal boot USB state to appear.")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Request supported MediaTek Preloader boot modes over USB 0E8D:2000."
    )
    parser.add_argument(
        "--mode",
        default="menu",
        help="Mode key or exact token. Use --list-modes to show the mode requests identified in this image.",
    )
    parser.add_argument(
        "--transport",
        choices=("auto", "usb", "serial"),
        default="auto",
        help="auto prefers PyUSB bulk endpoints and falls back to a matching pyserial CDC-ACM port.",
    )
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help="CDC-ACM/serial baud rate.")
    parser.add_argument("--detect-timeout", type=float, default=0.0, help="Detection timeout in seconds; 0 means no limit.")
    parser.add_argument("--poll", type=float, default=0.25, help="USB detection polling interval in seconds.")
    parser.add_argument("--ready-timeout", type=float, default=15.0, help="Wait for Preloader READY in seconds.")
    parser.add_argument("--response-timeout", type=float, default=8.0, help="Wait for each protocol response in seconds.")
    parser.add_argument("--no-cdc-init", action="store_true", help="Skip CDC-ACM line-coding and DTR setup for raw USB transport.")
    parser.add_argument("--list-modes", action="store_true", help="List the six USB mode requests identified in this Preloader image.")
    parser.add_argument("--dry-run", action="store_true", help="Print the selected request without connecting to the device.")
    parser.add_argument("--yes", action="store_true", help="Skip the exact mode-name confirmation prompt.")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.list_modes:
        print_modes()
        return 0
    if args.detect_timeout < 0 or args.poll <= 0:
        print("[ERROR] Detection timeout must be >= 0 and poll must be > 0.", file=sys.stderr)
        return 2
    if args.baud <= 0 or args.ready_timeout <= 0 or args.response_timeout <= 0:
        print("[ERROR] Baud rate and protocol timeouts must be greater than zero.", file=sys.stderr)
        return 2

    try:
        mode = interactive_mode() if args.mode.strip().lower() == "menu" else choose_mode(args.mode)
        confirm_mode(mode, args.yes)
        if args.dry_run:
            print("[DRY RUN] No USB/serial device was opened and no request was sent.")
            return 0
        link = wait_for_link(
            args.transport,
            args.detect_timeout,
            args.poll,
            args.baud,
            0.1,
            not args.no_cdc_init,
        )
        print(f"[OPEN] Connected using {link.name}")
        try:
            run_mode(link, mode, args.ready_timeout, args.response_timeout)
        finally:
            link.close()
        return 0
    except KeyboardInterrupt:
        print("\n[STOP] Cancelled by user.")
        return 130
    except TimeoutError as exc:
        print(f"[TIMEOUT] {exc}", file=sys.stderr)
        return 3
    except DeviceForbidden as exc:
        print(f"[FORBIDDEN] {exc}", file=sys.stderr)
        return 4
    except CommandRejected as exc:
        print(f"[REJECTED] {exc}", file=sys.stderr)
        return 5
    except (ProtocolError, RuntimeError, OSError, ValueError) as exc:
        print(f"[ERROR] {exc}", file=sys.stderr)
        return 6
    except Exception as exc:
        print(f"[UNEXPECTED] {type(exc).__name__}: {exc}", file=sys.stderr)
        return 7


if __name__ == "__main__":
    raise SystemExit(main())
