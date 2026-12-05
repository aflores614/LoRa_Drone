"""...........................................................
-- Engineer: Andres Flores
-- Description: interfacing with a LoRa module using AT 
-- commands via a serial connection. It is designed for 
-- managing communication parameters, sending and receiving 
-- commands, and configuring LoRa settings.
--
-- Signed "CMD:" packets from the ground station are handed to a
-- packet hook (see command_handler.py) wherever a packet is read,
-- so they are handled whether the drone is waiting at a menu prompt,
-- flying a movement, or in Follow mode.
................................................................"""
import logging
import queue
import threading
import time

import serial

from config import get_config

MAX_PAYLOAD_BYTES = 240  # RYLR998 limit for one AT+SEND payload
CMD_PENDING = "__CMD__"  # returned by read_command when a ground-station command needs the main thread

# One writer / one reader at a time so threads cannot interleave AT strings
# or steal each other's lines from the same port.
_tx_lock = threading.RLock()
_rx_lock = threading.RLock()

_default_ser = None
_default_address = None
_packet_hook = None
_last_rx = 0.0

_tx_queue = queue.Queue(maxsize=50)
_tx_thread = None
_tx_thread_lock = threading.Lock()

_poll_buf = bytearray()


def set_default_link(ser, address):
    """Register the LoRa port used by notify() (so flight modules need no port of their own)."""
    global _default_ser, _default_address
    _default_ser = ser
    _default_address = address


def set_packet_hook(fn):
    """fn(packet) -> True if it consumed the packet (it is then not returned to the reader)."""
    global _packet_hook
    _packet_hook = fn


def last_rx_time():
    """Time of the last valid +RCV packet (of any kind, including consumed commands)."""
    return _last_rx


def notify(text):
    """Send a text message to the ground station; ignored if no link was registered."""
    if _default_ser is None:
        return False
    return send_command(_default_ser, _default_address, text)


def send_command(ser, ADDRESS, command):
    try:
        payload = command.encode("utf-8", errors="replace")
        if len(payload) > MAX_PAYLOAD_BYTES:
            logging.warning("LoRa payload truncated from %d bytes", len(payload))
            payload = payload[:MAX_PAYLOAD_BYTES]
        frame = b"AT+SEND=" + str(ADDRESS).encode() + b"," + str(len(payload)).encode() + b"," + payload + b"\r\n"
        with _tx_lock:
            ser.write(frame)
            time.sleep(get_config()["lora"]["tx_gap_s"])  # Wait for the command to be processed
        return True
    except Exception as e:
        logging.error("Error Send command: %s", e)
        return False


def _tx_worker():
    while True:
        ser, address, text = _tx_queue.get()
        send_command(ser, address, text)


def send_async(ser, ADDRESS, command):
    """Queue a message and return at once (a worker thread sends it with the usual TX gap).

    Used where the caller must not stall, e.g. the Follow control loop.
    """
    global _tx_thread
    with _tx_thread_lock:
        if _tx_thread is None or not _tx_thread.is_alive():
            _tx_thread = threading.Thread(target=_tx_worker, name="lora-tx", daemon=True)
            _tx_thread.start()
    try:
        _tx_queue.put_nowait((ser, ADDRESS, command))
        return True
    except queue.Full:
        logging.warning("LoRa TX queue full, message dropped: %s", command[:40])
        return False


def notify_async(text):
    if _default_ser is None:
        return False
    return send_async(_default_ser, _default_address, text)


def _query(ser, command, prefix):
    """Send an AT query and return the value of the line starting with prefix (None if absent)."""
    with _tx_lock, _rx_lock:
        ser.write((command + "\r\n").encode())
        time.sleep(0.5)  # Wait for the response
        response = ser.read_all()
    for line in response.splitlines():
        text = line.decode("utf-8", errors="replace").strip()
        if text.startswith(prefix):
            return text.split("=", 1)[1].strip()
    return None


def get_address(ser):
    return _query(ser, "AT+ADDRESS?", "+ADDRESS=")


def get_network(ser):
    return _query(ser, "AT+NETWORKID?", "+NETWORKID=")


def set_parameter(ser, SF, BW, CR, preamble):
    """AT+PARAMETER=<SF>,<BW>,<CR>,<Programmed Preamble> (RYLR998)."""
    command = f'AT+PARAMETER={SF},{BW},{CR},{preamble}'
    with _tx_lock:
        ser.write((command + '\r\n').encode())
        time.sleep(0.5)
    response = _query(ser, "AT+PARAMETER?", "+PARAMETER=")
    print(response)
    return response


def parse_rcv(raw):
    """Parse '+RCV=<sender>,<length>,<data>,<rssi>,<snr>' (bytes or str).

    The declared length is used so payloads containing commas stay intact.
    Returns a dict, or None if the line is not a well-formed +RCV line.
    """
    if isinstance(raw, str):
        raw = raw.encode("utf-8", errors="replace")
    raw = raw.strip()
    if not raw.startswith(b"+RCV="):
        return None
    try:
        sender, length, rest = raw[5:].split(b",", 2)
        n = int(length)
        if 0 <= n <= len(rest) and rest[n:n + 1] == b",":
            data, tail = rest[:n], rest[n + 1:]
            rssi, snr = tail.split(b",", 1)
        else:
            data, rssi, snr = rest.rsplit(b",", 2)
        return {
            "sender": sender.decode("ascii", errors="replace").strip(),
            "payload": data.decode("utf-8", errors="replace"),
            "rssi": rssi.decode("ascii", errors="replace").strip(),
            "snr": snr.decode("ascii", errors="replace").strip(),
        }
    except ValueError:
        return None


def _deliver(packet):
    """Record the packet as received; True if the packet hook consumed it."""
    global _last_rx
    _last_rx = time.time()
    if _packet_hook is None:
        return False
    try:
        return bool(_packet_hook(packet))
    except Exception:
        logging.exception("Packet hook failed")
        return True


def read_packet(ser, timeout_s, idle=None, interrupt=None):
    """Return the next valid, non-consumed +RCV packet within timeout_s seconds, or None.

    idle() is called whenever a read times out without data (about once a second);
    returns early with None if the `interrupt` event is set.
    """
    end_time = time.time() + timeout_s
    with _rx_lock:
        while time.time() < end_time:
            if interrupt is not None and interrupt.is_set():
                return None
            packet = parse_rcv(ser.readline())
            if packet is None:
                if idle is not None:
                    idle()
                continue
            if _deliver(packet):
                continue
            return packet
    return None


def poll_packets(ser):
    """Non-blocking read: return the complete non-consumed packets that have arrived."""
    packets = []
    with _rx_lock:
        waiting = ser.in_waiting
        if waiting:
            _poll_buf.extend(ser.read(waiting))
        while True:
            end = _poll_buf.find(b"\n")
            if end < 0:
                break
            line = bytes(_poll_buf[:end + 1])
            del _poll_buf[:end + 1]
            packet = parse_rcv(line)
            if packet is not None and not _deliver(packet):
                packets.append(packet)
        if len(_poll_buf) > 2048:
            _poll_buf.clear()
    return packets


def reset_poll_buffer():
    _poll_buf.clear()


def read_command(ser, timeout_s=None, idle=None, interrupt=None):
    """Wait for the operator's text reply; returns "No input" on timeout.

    Returns CMD_PENDING if `interrupt` is set (a ground-station command is waiting for the main thread).
    """
    if timeout_s is None:
        timeout_s = get_config()["lora"]["read_timeout_s"]
    end_time = time.time() + timeout_s
    while True:
        if interrupt is not None and interrupt.is_set():
            return CMD_PENDING
        remaining = end_time - time.time()
        if remaining <= 0:
            return "No input"
        packet = read_packet(ser, remaining, idle=idle, interrupt=interrupt)
        if packet is None:
            if interrupt is not None and interrupt.is_set():
                return CMD_PENDING
            return "No input"
        payload = packet["payload"].strip()
        # Link-test traffic (late TEST replies from the ground station) is not an operator answer.
        if payload == "ACK" or payload.startswith("TEST:"):
            logging.info("Ignored link-test packet: %s", payload)
            continue
        logging.info("Signal Strength: " + packet["rssi"])
        return payload


if __name__ == "__main__":
    lora = get_config()["lora"]
    ser = serial.Serial(lora["port"], lora["baud"], timeout=1)
    set_parameter(ser, lora["sf"], lora["bw"], lora["cr"], lora["preamble"])
