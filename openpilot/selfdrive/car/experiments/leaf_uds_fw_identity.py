"""
EXPERIMENT BUILD ONLY — read-only 0x75D identity query (UDS ``22 F1 88``) that
feeds the single-shot probe's ``recorded_fw_identity`` gate.

Why a probe-specific path (and NOT the fingerprinting FW tables)
----------------------------------------------------------------
The standard Nissan FW query (``opendbc/car/nissan/values.py`` /
``fingerprints.py``) never addresses 0x75D (SILENCE_DESK_REPORT A.3). Adding
0x75D there would change which ECUs are queried / required for EVERY Nissan
start and could alter fuzzy/exact FW matching. This module therefore leaves the
shared tables untouched and issues its own, separate query AFTER ``get_car`` has
already finished recognising the car. Car recognition cannot depend on it: by the
time this runs, ``CP`` is fixed, and the result is only ever handed to the
probe's identity gate.

What goes on the wire (exhaustive)
----------------------------------
Only through opendbc's ``IsoTpParallelQuery`` (the same ISO-TP engine the FW query
uses), with the frozen constants below — there is no argument for address, bus
or payload:

- request : ``0x75D`` bus 0, ISO-TP single frame ``03 22 F1 88 00 00 00 00``
- if the ECU answers with a first frame: ISO-TP flow control
            ``0x75D`` bus 0, ``30 00 0A 00 00 00 00 00`` (opendbc's standard FC)

``22`` (ReadDataByIdentifier) is read-only. Responses are accepted only from
``0x77D`` on bus 0 (``IsoTpParallelQuery`` filters bus and RX address).

Fail-closed
-----------
Any failure — no answer, timeout, negative response (``7F ..``), short or
malformed ISO-TP, wrong service / DID echo, empty, over-long or non-printable-
ASCII body, or any exception — yields ``""``. ``""`` never equals the target
identity, so the probe gate fails and nothing fires. A well-formed answer with a
DIFFERENT identity is returned as-is and fails the gate's exact comparison.

Bounded
-------
``get_data`` is given a short per-response timeout and a hard total timeout.
The full reassembled response is returned raw (empty expected prefix), so a
``7F 22 78`` (responsePending) is treated as a negative response rather than
extending the wait. Worst case wall time is about ``IDENTITY_TOTAL_TIMEOUT_S``
plus one CAN-socket receive timeout.
"""
from __future__ import annotations

from collections.abc import Callable
from typing import NamedTuple

# ----------------------------------------------------------------------------
# Frozen query definition. Literals only.
# ----------------------------------------------------------------------------
IDENTITY_REQUEST_ADDRESS = 0x75D
IDENTITY_RESPONSE_ADDRESS = 0x77D
IDENTITY_RESPONSE_OFFSET = IDENTITY_RESPONSE_ADDRESS - IDENTITY_REQUEST_ADDRESS  # 0x20
# Bus 0 reaches 0x75D with the relay closed (route 66/67). Bus 1 does not (route 6b).
IDENTITY_BUS = 0

# UDS ReadDataByIdentifier, DID 0xF188 (ECU software number). Read-only.
IDENTITY_REQUEST = bytes((0x22, 0xF1, 0x88))
IDENTITY_POSITIVE_PREFIX = bytes((0x62, 0xF1, 0x88))
UDS_NEGATIVE_RESPONSE = 0x7F

# Bounds. Per-response timeout: time allowed for the first/next ISO-TP frame.
# Total timeout: hard ceiling for the whole query.
IDENTITY_RESPONSE_TIMEOUT_S = 0.3
IDENTITY_TOTAL_TIMEOUT_S = 1.0

# Sanity bound on the identity body (route 66 answer is 10 chars).
IDENTITY_MAX_LEN = 32


class IdentityResult(NamedTuple):
  identity: str  # "" on any failure (fail-closed)
  reason: str    # "ok" or a failure tag


def parse_identity_response(dat: bytes | None) -> IdentityResult:
  """Validate a reassembled UDS response to ``22 F1 88``.

  ``dat`` is the full ISO-TP payload (service byte first). Returns the identity
  only for ``62 F1 88`` + 1..IDENTITY_MAX_LEN printable ASCII bytes; ``""``
  otherwise.
  """
  if dat is None:
    return IdentityResult("", "no_answer")
  dat = bytes(dat)
  if len(dat) == 0:
    return IdentityResult("", "empty_response")
  if dat[0] == UDS_NEGATIVE_RESPONSE:
    nrc = dat[2] if len(dat) > 2 else -1
    return IdentityResult("", f"negative_response:{nrc:#04x}" if nrc >= 0 else "negative_response")
  if dat[0] != IDENTITY_POSITIVE_PREFIX[0]:
    return IdentityResult("", "unexpected_service")
  if len(dat) < len(IDENTITY_POSITIVE_PREFIX):
    return IdentityResult("", "short_response")
  if dat[:len(IDENTITY_POSITIVE_PREFIX)] != IDENTITY_POSITIVE_PREFIX:
    return IdentityResult("", "wrong_did")
  body = dat[len(IDENTITY_POSITIVE_PREFIX):]
  if len(body) == 0:
    return IdentityResult("", "short_response")
  if len(body) > IDENTITY_MAX_LEN:
    return IdentityResult("", "too_long")
  if not all(0x20 <= b <= 0x7E for b in body):
    return IdentityResult("", "non_ascii")
  return IdentityResult(body.decode("ascii"), "ok")


QueryFn = Callable[[Callable, Callable], "bytes | None"]


def _isotp_query(can_send: Callable, can_recv: Callable,
                 response_timeout_s: float = IDENTITY_RESPONSE_TIMEOUT_S,
                 total_timeout_s: float = IDENTITY_TOTAL_TIMEOUT_S) -> bytes | None:
  """Send ``22 F1 88`` to 0x75D/bus0 via opendbc ISO-TP; return the raw response.

  Uses an EMPTY expected-response prefix so the complete reassembled payload is
  returned whatever it is (positive, negative, wrong DID); all validation is done
  in :func:`parse_identity_response`. Returns None if nothing complete arrived.
  """
  # Imported lazily so the probe/wiring modules stay importable without opendbc.
  from opendbc.car.isotp_parallel_query import IsoTpParallelQuery

  query = IsoTpParallelQuery(can_send, can_recv, IDENTITY_BUS, [IDENTITY_REQUEST_ADDRESS],
                             [IDENTITY_REQUEST], [b""], response_offset=IDENTITY_RESPONSE_OFFSET,
                             response_pending_timeout=response_timeout_s)
  results = query.get_data(response_timeout_s, total_timeout=total_timeout_s)
  return results.get((IDENTITY_REQUEST_ADDRESS, None))


def query_identity(can_send: Callable, can_recv: Callable,
                   query_fn: Callable[..., bytes | None] | None = None,
                   response_timeout_s: float = IDENTITY_RESPONSE_TIMEOUT_S,
                   total_timeout_s: float = IDENTITY_TOTAL_TIMEOUT_S) -> IdentityResult:
  """Run the bounded, read-only identity query. Never raises; fail-closed."""
  fn = query_fn or _isotp_query
  try:
    dat = fn(can_send, can_recv, response_timeout_s=response_timeout_s,
             total_timeout_s=total_timeout_s)
  except Exception as e:  # any failure must fail closed
    return IdentityResult("", f"query_error:{type(e).__name__}")
  try:
    return parse_identity_response(dat)
  except Exception as e:
    return IdentityResult("", f"parse_error:{type(e).__name__}")
