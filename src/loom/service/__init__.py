"""Loom as a service: a network described by a client, run in a process of its own.

A client sends a description of a network in meters, starts a run and receives
frames with the positions of the aircraft while the run advances. Commands
travel over HTTP and frames over a WebSocket (``docs/service.md``).

Layers:

- ``description``: the document a client sends, validated entry by entry;
- ``session``: one run built from a description, advanced one decision
  interval at a time, with the toy demand, the state and the frames. It has no
  web dependency and is what the tests drive;
- ``pacing``: the worker that advances a session at a rate of simulated
  seconds per real second, and hands frames to the subscribers;
- ``app``: the HTTP and WebSocket application (needs the ``service`` extra).

The core of Loom never imports this package (``tests/test_layers.py``). Loom
holds no geography: positions are meters in the local frame the client chose.
"""

from loom.service.description import (
    PROTOCOL_VERSION,
    CorridorDescription,
    DescriptionError,
    NetworkDescription,
    parse_description,
)
from loom.service.session import Session

__all__ = [
    "PROTOCOL_VERSION",
    "CorridorDescription",
    "DescriptionError",
    "NetworkDescription",
    "Session",
    "parse_description",
]
