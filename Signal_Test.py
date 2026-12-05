"""...........................................................
-- Engineer: Andres Flores
-- Description: script performs a signal connection test for
-- a drone using LoRa communication, with a thread that monitors 
-- the signal. When the ground station stops answering, the thread
-- sets flight_state.link_lost; the flight functions then return
-- LINK_LOST and the main thread brings the drone home. The thread
-- never sends MAVLink commands itself (the main thread owns the
-- MAVLink connection).
-- Use link_monitor() around any flight action; it starts the thread
-- and always stops it (and waits for it) afterwards, so the monitor
-- and the menu never read the LoRa port at the same time.
................................................................"""
import logging
import threading
import time
from contextlib import contextmanager

import serial

import flight_state
from config import get_config
from LoRa_Commands import send_command, read_packet, last_rx_time

thread_stop_event = threading.Event()
_thread = None
_ser = None


def rx_test(ser, timeout_s=None):
    """True if any packet (including a signed ground-station command) arrived in time."""
    if timeout_s is None:
        timeout_s = get_config()["link_monitor"]["rx_timeout_s"]
    started = time.time()
    read_packet(ser, timeout_s)
    return last_rx_time() >= started


def tx_test(ser, GC_Address):
    send_command(ser, GC_Address, "TEST: ")
    return rx_test(ser)


def signal_connection(ser, GC_Address):
    monitor = get_config()["link_monitor"]
    signal_loss = 0
    while not thread_stop_event.is_set():
        try:
            signal_connect = tx_test(ser, GC_Address)
        except (serial.SerialException, OSError) as exc:
            logging.error("Link monitor serial error: %s", exc)
            signal_connect = False
        if signal_connect:
            signal_loss = 0
        else:
            signal_loss += 1
            logging.warning("LoRa link: no reply (%d/%d)", signal_loss, monitor["loss_count_to_rth"])
            if signal_loss >= monitor["loss_count_to_rth"]:
                logging.error("LoRa link lost")
                flight_state.link_lost.set()
                return
        thread_stop_event.wait(monitor["period_s"])


def start_thread_singal_connection(ser, GC_Address):
    """Start the monitor (if enabled). Returns the thread, or None if disabled."""
    global _thread, _ser
    if not get_config()["features"]["link_loss_monitor"]:
        return None
    if _thread is not None and _thread.is_alive():
        return _thread
    thread_stop_event.clear()
    _ser = ser
    _thread = threading.Thread(target=signal_connection, args=(ser, GC_Address),
                               name="link-monitor", daemon=True)
    _thread.start()
    return _thread


def stop_signal_connection_thread():
    """Stop the monitor and wait until it has really finished."""
    global _thread
    thread_stop_event.set()
    thread = _thread
    if thread is not None:
        thread.join(timeout=get_config()["link_monitor"]["rx_timeout_s"]
                    + get_config()["lora"]["tx_gap_s"] + 2)
        _thread = None
    if _ser is not None:
        try:
            _ser.reset_input_buffer()  # drop late replies so they are not read as operator input
        except Exception:
            pass


@contextmanager
def link_monitor(ser, GC_Address):
    start_thread_singal_connection(ser, GC_Address)
    try:
        yield
    finally:
        stop_signal_connection_thread()


if __name__ == "__main__":
    lora = get_config()["lora"]
    ser = serial.Serial(lora["port"], lora["baud"], timeout=1)
    with link_monitor(ser, lora["ground_address"]):
        time.sleep(40)
    print("link lost:", flight_state.link_lost.is_set())
