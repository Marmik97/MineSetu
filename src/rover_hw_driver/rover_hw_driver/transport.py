"""Non-blocking byte transport abstraction (SerialTransport and PtyTransport)."""

from __future__ import annotations

from abc import ABC, abstractmethod
import errno
import os
import select
import termios
import tty


class Transport(ABC):
    """Abstract non-blocking byte stream transport."""

    @abstractmethod
    def open(self) -> None:
        """Open transport endpoint."""

    @abstractmethod
    def close(self) -> None:
        """Close transport endpoint."""

    @abstractmethod
    def read(self, max_bytes: int = 512) -> bytes:
        """Read up to max_bytes without blocking. Returns b'' when no data is ready."""

    @abstractmethod
    def write(self, data: bytes) -> int:
        """Write all bytes in data and return byte count written."""

    @property
    @abstractmethod
    def is_open(self) -> bool:
        """Whether transport is currently open."""

    @property
    @abstractmethod
    def endpoint_name(self) -> str:
        """Human-readable port or PTY path."""


_TERMIOS_BAUD_MAP: dict[int, int] = {
    9600: termios.B9600,
    19200: termios.B19200,
    38400: termios.B38400,
    57600: termios.B57600,
    115200: termios.B115200,
    230400: termios.B230400,
    460800: getattr(termios, "B460800", termios.B115200),
    921600: getattr(termios, "B921600", termios.B115200),
}


def _configure_raw_fd(fd: int, baudrate: int | None = None) -> None:
    """Put a POSIX terminal/PTY file descriptor into raw 8N1 non-echo mode."""
    tty.setraw(fd, when=termios.TCSANOW)
    attrs = termios.tcgetattr(fd)
    attrs[0] &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP | termios.INLCR | termios.IGNCR | termios.ICRNL | termios.IXON | termios.IXOFF)
    attrs[1] &= ~termios.OPOST
    attrs[2] &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | getattr(termios, "CRTSCTS", 0))
    attrs[2] |= termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN)
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    if baudrate is not None:
        if baudrate not in _TERMIOS_BAUD_MAP:
            raise ValueError(f"Unsupported POSIX termios baudrate: {baudrate}")
        bconst = _TERMIOS_BAUD_MAP[baudrate]
        attrs[4] = bconst
        attrs[5] = bconst
    termios.tcsetattr(fd, termios.TCSANOW, attrs)


class SerialTransport(Transport):
    """Hardware UART transport (921600 8N1 default). Uses pyserial when installed, POSIX termios fallback."""

    def __init__(self, port: str, baudrate: int = 921600) -> None:
        self._port = str(port)
        self._baudrate = int(baudrate)
        self._ser = None
        self._fd: int | None = None

    @property
    def endpoint_name(self) -> str:
        return f"{self._port}@{self._baudrate}"

    @property
    def is_open(self) -> bool:
        if self._ser is not None:
            return bool(self._ser.is_open)
        return self._fd is not None

    def open(self) -> None:
        if self.is_open:
            return
        try:
            import serial  # type: ignore

            self._ser = serial.Serial(
                port=self._port,
                baudrate=self._baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0.0,
                write_timeout=0.05,
                xonxoff=False,
                rtscts=False,
                dsrdtr=False,
            )
            return
        except ImportError:
            pass

        fd = os.open(self._port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            _configure_raw_fd(fd, baudrate=self._baudrate)
        except Exception:
            os.close(fd)
            raise
        self._fd = fd

    def close(self) -> None:
        if self._ser is not None:
            try:
                self._ser.close()
            finally:
                self._ser = None
        if self._fd is not None:
            try:
                os.close(self._fd)
            finally:
                self._fd = None

    def read(self, max_bytes: int = 512) -> bytes:
        if self._ser is not None:
            waiting = self._ser.in_waiting
            to_read = min(max_bytes, max(waiting, 1)) if waiting > 0 else 0
            if to_read <= 0:
                return b""
            return bytes(self._ser.read(to_read))
        if self._fd is None:
            raise RuntimeError(f"SerialTransport({self._port}) is not open")
        rlist, _, _ = select.select([self._fd], [], [], 0.0)
        if not rlist:
            return b""
        try:
            return os.read(self._fd, max_bytes)
        except BlockingIOError:
            return b""
        except OSError as exc:
            if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                return b""
            raise

    def write(self, data: bytes) -> int:
        if not data:
            return 0
        if self._ser is not None:
            return int(self._ser.write(data) or 0)
        if self._fd is None:
            raise RuntimeError(f"SerialTransport({self._port}) is not open")
        total = 0
        view = memoryview(data)
        while total < len(data):
            _, wlist, _ = select.select([], [self._fd], [], 0.05)
            if not wlist:
                raise TimeoutError(f"Write timed out on {self._port}")
            written = os.write(self._fd, view[total:])
            total += written
        return total


class PtyTransport(Transport):
    """POSIX pseudo-terminal transport for fake_mcu and software-in-the-loop testing.

    Can operate in two modes:
      1. `PtyTransport.create_pair()`: allocates a master/slave PTY pair via `os.openpty()`,
         returning `(host_transport, mcu_transport)` where `host_transport.slave_path` is a real
         `/dev/pts/N` device path that even `SerialTransport` can open directly!
      2. `PtyTransport(path="/dev/pts/N")`: opens an existing PTY slave device in raw non-blocking mode.
    """

    def __init__(self, path: str = "", fd: int | None = None, slave_path: str = "", owns_slave_fd: int | None = None) -> None:
        self._path = path
        self._fd = fd
        self._slave_path = slave_path or path
        self._keepalive_slave_fd = owns_slave_fd

    @classmethod
    def create_endpoint(cls) -> PtyTransport:
        """Create a master PTY transport and expose `.slave_path` (`/dev/pts/N`) for a SerialTransport client."""
        master_fd, slave_fd = os.openpty()
        os.set_blocking(master_fd, False)
        _configure_raw_fd(slave_fd, baudrate=None)
        slave_name = os.ttyname(slave_fd)
        return cls(path=slave_name, fd=master_fd, slave_path=slave_name, owns_slave_fd=slave_fd)

    @classmethod
    def create_pair(cls) -> tuple[PtyTransport, PtyTransport]:
        """Create a connected `(driver_pty, mcu_pty)` pair backed by `os.openpty()`."""
        master_fd, slave_fd = os.openpty()
        os.set_blocking(master_fd, False)
        os.set_blocking(slave_fd, False)
        _configure_raw_fd(slave_fd, baudrate=None)
        slave_name = os.ttyname(slave_fd)
        driver_side = cls(path=slave_name, fd=slave_fd, slave_path=slave_name)
        mcu_side = cls(path=f"master:{slave_name}", fd=master_fd, slave_path=slave_name)
        return driver_side, mcu_side

    @property
    def slave_path(self) -> str:
        return self._slave_path

    @property
    def endpoint_name(self) -> str:
        return self._path or self._slave_path

    @property
    def is_open(self) -> bool:
        return self._fd is not None

    def open(self) -> None:
        if self._fd is not None:
            return
        if not self._path:
            raise ValueError("PtyTransport requires a path or must be constructed via create_pair/create_endpoint")
        fd = os.open(self._path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        _configure_raw_fd(fd, baudrate=None)
        self._fd = fd

    def close(self) -> None:
        if self._fd is not None:
            try:
                os.close(self._fd)
            except OSError:
                pass
            self._fd = None
        if self._keepalive_slave_fd is not None:
            try:
                os.close(self._keepalive_slave_fd)
            except OSError:
                pass
            self._keepalive_slave_fd = None

    def read(self, max_bytes: int = 512) -> bytes:
        if self._fd is None:
            return b""
        rlist, _, _ = select.select([self._fd], [], [], 0.0)
        if not rlist:
            return b""
        try:
            return os.read(self._fd, max_bytes)
        except BlockingIOError:
            return b""
        except OSError as exc:
            if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK, errno.EIO):
                return b""
            raise

    def write(self, data: bytes) -> int:
        if not data:
            return 0
        if self._fd is None:
            raise RuntimeError("PtyTransport is not open")
        total = 0
        view = memoryview(data)
        while total < len(data):
            _, wlist, _ = select.select([], [self._fd], [], 0.05)
            if not wlist:
                raise TimeoutError(f"Write timed out on PTY {self.endpoint_name}")
            written = os.write(self._fd, view[total:])
            total += written
        return total
