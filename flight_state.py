"""Shared flags between the link monitor thread and the flight code."""
import threading

# Set by the link monitor when the ground station stops answering.
# Flight loops stop and return LINK_LOST so the main thread can bring the drone home.
link_lost = threading.Event()
