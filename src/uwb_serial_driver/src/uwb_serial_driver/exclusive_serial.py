import errno
import fcntl
import os
import struct
import subprocess
import termios
import tty


DEFAULT_DTR = True
DEFAULT_RTS = False
INPUT_TRANSFORMS = (termios.ICRNL | termios.INLCR | termios.IGNCR |
                    termios.IGNPAR | termios.INPCK | termios.ISTRIP | termios.PARMRK)
LOCAL_PROCESSING = termios.ICANON | termios.ECHO | termios.ECHONL | termios.ISIG | termios.IEXTEN


def require_unoccupied(path):
    """Check non-flock readers too. Never stop another process."""
    if not os.path.exists(path):
        raise FileNotFoundError(errno.ENOENT, "serial device not visible", path)
    try:
        result = subprocess.run(["fuser", path], stdout=subprocess.PIPE,
                                stderr=subprocess.PIPE, timeout=5)
    except subprocess.TimeoutExpired as error:
        raise OSError(errno.ETIMEDOUT, "serial ownership check timed out", path) from error
    if result.returncode == 0 or result.stdout.strip():
        raise BlockingIOError(errno.EBUSY, "serial port already in use: "
                              + result.stdout.decode("ascii", errors="replace").strip(), path)
    if result.returncode != 1 or result.stderr.strip():
        raise OSError(errno.EACCES, "cannot establish serial ownership", path)


def serial_settings(fd):
    attrs = termios.tcgetattr(fd)
    bits = struct.unpack("I", fcntl.ioctl(fd, termios.TIOCMGET, struct.pack("I", 0)))[0]
    return dict(eight_bits=(attrs[2] & termios.CSIZE) == termios.CS8,
                parity=bool(attrs[2] & (termios.PARENB | getattr(termios, "CMSPAR", 0))),
                two_stop_bits=bool(attrs[2] & termios.CSTOPB),
                hardware_flow=bool(attrs[2] & getattr(termios, "CRTSCTS", 0)),
                software_flow=bool(attrs[0] & (termios.IXON | termios.IXOFF | termios.IXANY)),
                input_transforms=bool(attrs[0] & INPUT_TRANSFORMS),
                output_processing=bool(attrs[1] & termios.OPOST),
                local_processing=bool(attrs[3] & LOCAL_PROCESSING),
                hangup_on_close=bool(attrs[2] & termios.HUPCL),
                receiver_enabled=bool(attrs[2] & termios.CREAD),
                local=bool(attrs[2] & termios.CLOCAL),
                input_speed=attrs[4], output_speed=attrs[5],
                dtr=bool(bits & termios.TIOCM_DTR), rts=bool(bits & termios.TIOCM_RTS))

BAUD = {
    9600: termios.B9600,
    19200: termios.B19200,
    38400: termios.B38400,
    57600: termios.B57600,
    115200: termios.B115200,
}
for name in ("B230400", "B460800", "B921600"):
    if hasattr(termios, name):
        BAUD[int(name[1:])] = getattr(termios, name)


def _set_control_lines(fd: int, dtr: bool, rts: bool) -> None:
    required = ("TIOCMGET", "TIOCMSET", "TIOCM_DTR", "TIOCM_RTS")
    if any(not hasattr(termios, name) for name in required):
        raise OSError(errno.ENOTSUP, "serial control-line ioctl is unavailable")
    bits = struct.unpack(
        "I", fcntl.ioctl(fd, termios.TIOCMGET, struct.pack("I", 0))
    )[0]
    bits = bits | termios.TIOCM_DTR if dtr else bits & ~termios.TIOCM_DTR
    bits = bits | termios.TIOCM_RTS if rts else bits & ~termios.TIOCM_RTS
    fcntl.ioctl(fd, termios.TIOCMSET, struct.pack("I", bits))


def open_locked(
    path: str,
    baud: int,
    dtr: bool = DEFAULT_DTR,
    rts: bool = DEFAULT_RTS,
) -> int:
    if baud not in BAUD:
        raise ValueError("unsupported baud {}".format(baud))
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        try:
            fcntl.ioctl(fd, termios.TIOCEXCL)
        except OSError as error:
            raise OSError(error.errno, "cannot acquire tty exclusivity on " + path) from error
        tty.setraw(fd)
        attrs = termios.tcgetattr(fd)
        # setraw() does not guarantee stop bits, hardware flow control or CLOCAL.
        attrs[0] &= ~(termios.IXON | termios.IXOFF | termios.IXANY | INPUT_TRANSFORMS)
        attrs[1] &= ~termios.OPOST
        attrs[3] &= ~LOCAL_PROCESSING
        attrs[2] &= ~(termios.CSIZE | termios.PARENB | termios.PARODD |
                      termios.CSTOPB | getattr(termios, "CRTSCTS", 0) |
                      getattr(termios, "CMSPAR", 0) | termios.HUPCL)
        attrs[2] |= termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[4], attrs[5] = BAUD[baud], BAUD[baud]
        attrs[6][termios.VMIN], attrs[6][termios.VTIME] = 0, 1
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        try:
            _set_control_lines(fd, bool(dtr), bool(rts))
        except OSError as error:
            reason = error.strerror or str(error)
            raise OSError(
                error.errno or errno.EIO,
                "cannot set DTR={} RTS={} on {}: {}".format(
                    bool(dtr), bool(rts), path, reason
                ),
            ) from error
        actual = serial_settings(fd)
        if (not actual["eight_bits"] or actual["parity"] or actual["two_stop_bits"]
                or actual["hardware_flow"] or actual["software_flow"]
                or actual["input_transforms"] or actual["output_processing"]
                or actual["local_processing"] or actual["hangup_on_close"]
                or not actual["receiver_enabled"] or not actual["local"]
                or actual["input_speed"] != BAUD[baud] or actual["output_speed"] != BAUD[baud]
                or actual["dtr"] != bool(dtr) or actual["rts"] != bool(rts)):
            raise OSError(errno.EIO, "serial configuration readback failed on " + path)
        return fd
    except Exception:
        os.close(fd)
        raise
