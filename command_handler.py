"""...........................................................
-- Description: receives signed ground-station commands (see
-- command_protocol.py), checks them, and passes valid ones to a
-- dispatch function. Installed as the LoRa packet hook, so it works
-- while the drone waits at a menu prompt, flies, or follows.
--
-- Checks, in order: signature (unsigned or forged packets are dropped
-- without any reply), repeated number (answered with the stored reply,
-- the command is not run again), number not higher than the last
-- accepted (STALE: replayed or delayed), well-formed command and
-- argument. Every accepted command gets exactly one reply.
--
-- The last accepted number is saved to disk for commands that change
-- something, so a replay still fails after the Pi reboots.
................................................................"""
import json
import logging
import os
import threading
import time
from collections import OrderedDict

import command_protocol as proto

CACHE_SIZE = 32
NO_PERSIST = ("STATUS",)  # harmless to repeat, so no disk write for the periodic keep-alive


class CommandHandler:
    def __init__(self, dispatch, send, key, state_path=None):
        """dispatch(name, arg) -> (result, code); send(text) transmits a reply."""
        self._dispatch = dispatch
        self._send = send
        self._key = key
        self._state_path = state_path
        self._lock = threading.RLock()
        self._cache = OrderedDict()
        self._last_seq = self._load_last_seq()
        self._warned_no_key = False
        self.last_authenticated = 0.0  # time of the last correctly signed command (any kind)
        self.counters = {"accepted": 0, "bad_signature": 0, "malformed": 0, "stale": 0, "duplicate": 0}

    # ---- persistence -------------------------------------------------------------
    def _load_last_seq(self):
        if not self._state_path:
            return 0
        try:
            with open(self._state_path, "r", encoding="utf-8") as f:
                return int(json.load(f)["last_seq"])
        except (OSError, ValueError, KeyError, TypeError):
            return 0

    def _save_last_seq(self):
        if not self._state_path:
            return
        tmp = self._state_path + ".tmp"
        try:
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump({"last_seq": self._last_seq}, f)
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp, self._state_path)
        except OSError as exc:
            logging.error("Cannot save command state: %s", exc)

    @property
    def last_seq(self):
        return self._last_seq

    # ---- receiving ---------------------------------------------------------------
    def on_packet(self, packet):
        """LoRa packet hook: True if the packet was a command packet (valid or not)."""
        payload = packet["payload"].strip()
        if not payload.startswith("CMD:"):
            return False
        if self._key is None:
            if not self._warned_no_key:
                logging.error("Command received but no key file is configured; ignoring all commands")
                self._warned_no_key = True
            return True
        text = proto.verify(self._key, payload)
        if text is None:
            self.counters["bad_signature"] += 1
            logging.warning("Command with bad signature dropped")
            return True
        parsed = proto.parse_command(text)
        if parsed is None:
            self.counters["malformed"] += 1
            logging.warning("Malformed signed command dropped: %s", text[:60])
            return True
        self.last_authenticated = time.time()
        self._handle(*parsed)
        return True

    def _reply(self, seq, name, result, code):
        reply = proto.build_response(self._key, seq, name, result, code)
        self._send(reply)
        return reply

    def _handle(self, seq, name, arg):
        with self._lock:
            if seq in self._cache:
                self.counters["duplicate"] += 1
                self._send(self._cache[seq])
                return
            if seq <= self._last_seq:
                self.counters["stale"] += 1
                self._reply(seq, name, "REJECT", f"STALE_{self._last_seq}")
                return
            try:
                result, code = self._dispatch(name, arg)
            except Exception:
                logging.exception("Command %s failed", name)
                result, code = "ERR", "INTERNAL"
            self.counters["accepted"] += 1
            self._last_seq = seq
            if name not in NO_PERSIST:
                self._save_last_seq()
            self._cache[seq] = self._reply(seq, name, result, code)
            while len(self._cache) > CACHE_SIZE:
                self._cache.popitem(last=False)
