"""Create the pre-shared key used to sign ground-station commands.

Run once on the Pi:      python3 make_key.py
Then copy the SAME file to the ground-station folder (next to its main.py)
by a trusted route (USB stick, not over LoRa). Anyone with this file can
command the drone: do not commit it, e-mail it or leave it on shared drives.
"""
import os
import secrets
import stat
import sys

import config


def main(force=False):
    path = config.resolve_path(config.get_config()["security"]["key_file"])
    if os.path.exists(path) and not force:
        print(f"{path} already exists. Use --force to replace it (the ground station must get the new key).")
        return 1
    with open(path, "w", encoding="utf-8") as f:
        f.write(secrets.token_hex(32) + "\n")
    try:
        os.chmod(path, stat.S_IRUSR | stat.S_IWUSR)
    except OSError:
        pass
    print(f"Key written to {path}")
    print("Copy this file to the ground station as command_key.txt.")
    return 0


if __name__ == "__main__":
    sys.exit(main("--force" in sys.argv))
