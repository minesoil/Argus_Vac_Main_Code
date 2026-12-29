"""Read stopped-controller evidence without opening any motor interface."""

import http.client
from pathlib import Path
import time

from .point_observer import (
    ACQUISITION_SECONDS, HOST, PORT, WatchdogUnavailable, bounded_get,
    decode_packet, response_body, trust_context,
)


MAX_STATE_BODY = 4096


def read_stopped_epoch(certificate):
    """Return a verified stopped epoch within the read budget, or None."""
    deadline = time.monotonic() + ACQUISITION_SECONDS
    try:
        if not Path(certificate).is_file():
            return None
        context = trust_context(certificate)
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return None
        # TCP connect and TLS handshake each have at most half the remaining budget.
        connection = http.client.HTTPSConnection(HOST, PORT, context=context,
                                                 timeout=remaining / 2)
        body = bounded_get(connection, '/state', {'X-Argus-Direct': '1'}, deadline,
                           lambda response: response_body(response, max_body=MAX_STATE_BODY))
        state = decode_packet(body)
    except (OSError, ValueError, TypeError, RecursionError,
            http.client.HTTPException, WatchdogUnavailable):
        return None

    if type(state) is not dict:
        return None
    epoch = state.get('epoch')
    if (state.get('mode') != 'stopped' or state.get('stop_confirmed') is not True
            or state.get('usb_lost') is not False or state.get('available') != ['manual']
            or state.get('simulation') is not False or state.get('guard_latched') is not True
            or any(type(value) is not int or value != 0
                   for value in (state.get('left'), state.get('right'), state.get('max_auto_percent')))
            or type(epoch) is not int or not 0 <= epoch <= 0xffffffff
            or time.monotonic() >= deadline):
        return None
    return epoch
