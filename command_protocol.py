"""...........................................................
-- Description: signed command protocol shared by the drone and the
-- ground station (an identical copy of this file lives in the ground
-- station folder; keep them the same).
--
-- Commands (ground station -> drone), carried as the payload of the
-- existing AT+SEND text packets:
--     CMD:<seq>:<NAME>[:<arg>]:<mac>
-- Replies (drone -> ground station):
--     RSP:<seq>:<NAME>:<OK|ACCEPTED|REJECT|ERR>:<code>:<mac>
--     STAT:<KEY>=<value>,<KEY>=<value>,...:<mac>
--
-- <mac> is the first 16 hex characters of HMAC-SHA256 over everything
-- before the final ":<mac>", using a pre-shared key that is kept in a
-- file (never in config.json or source code). <seq> is a number that
-- must grow with every command; the drone rejects any command whose
-- number is not higher than the last one it accepted, so a captured
-- packet cannot be replayed, and answers a repeated number with its
-- stored reply without running the command again.
--
-- The packets are signed, not encrypted: they cannot be forged or
-- replayed, but they can be read. Pure standard library, no hardware.
................................................................"""
import hashlib
import hmac
import re

MAC_LEN = 16
MIN_KEY_LEN = 16

# command name -> takes one argument
COMMANDS = {
    "FOLLOW": False,
    "LOCK": False,
    "UNLOCK": False,
    "STATUS": False,
    "LIDAR_ENABLE": False,
    "LIDAR_DISABLE": False,
    "FOLLOW_ENABLE": False,
    "FOLLOW_DISABLE": False,
    "SET_FOLLOW_DISTANCE": True,
    "SAVE_CONFIG": False,
}

_ARG_RE = re.compile(r"^[0-9A-Za-z._-]{1,16}$")
_MAC_RE = re.compile(r"^[0-9a-f]{%d}$" % MAC_LEN)


def load_key(path):
    """Read the pre-shared key from a text file; None if missing or too short."""
    try:
        with open(path, "r", encoding="utf-8") as f:
            key = f.read().strip()
    except OSError:
        return None
    if len(key) < MIN_KEY_LEN:
        return None
    return key.encode("utf-8")


def mac(key, text):
    return hmac.new(key, text.encode("utf-8"), hashlib.sha256).hexdigest()[:MAC_LEN]


def sign(key, text):
    return f"{text}:{mac(key, text)}"


def verify(key, signed):
    """Return the text without its MAC if the MAC is valid, otherwise None."""
    text, sep, tag = signed.rpartition(":")
    if not sep or not _MAC_RE.match(tag):
        return None
    return text if hmac.compare_digest(mac(key, text), tag) else None


def build_command(key, seq, name, arg=None):
    text = f"CMD:{seq}:{name}" + ("" if arg is None else f":{arg}")
    return sign(key, text)


def parse_command(text):
    """text (without MAC) -> (seq, name, arg) or None if malformed or unknown."""
    parts = text.split(":")
    if len(parts) not in (3, 4) or parts[0] != "CMD":
        return None
    seq_text, name = parts[1], parts[2]
    arg = parts[3] if len(parts) == 4 else None
    if not seq_text.isdigit() or len(seq_text) > 12 or name not in COMMANDS:
        return None
    if COMMANDS[name] != (arg is not None):
        return None
    if arg is not None and not _ARG_RE.match(arg):
        return None
    return int(seq_text), name, arg


def build_response(key, seq, name, result, code):
    return sign(key, f"RSP:{seq}:{name}:{result}:{code}")


def parse_response(text):
    parts = text.split(":")
    if len(parts) != 5 or parts[0] != "RSP" or not parts[1].isdigit():
        return None
    return {"seq": int(parts[1]), "name": parts[2], "result": parts[3], "code": parts[4]}


def build_status(key, fields):
    body = ",".join(f"{k}={v}" for k, v in fields.items())
    return sign(key, "STAT:" + body)


def parse_status(text):
    if not text.startswith("STAT:"):
        return None
    fields = {}
    for item in text[5:].split(","):
        k, sep, v = item.partition("=")
        if sep and k:
            fields[k] = v
    return fields
