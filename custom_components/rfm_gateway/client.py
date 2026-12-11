"""Client for communicating with an RFM Gateway device."""

from collections.abc import AsyncIterator
from dataclasses import dataclass
import json
from typing import Any

from aiohttp import ClientError, ClientTimeout

from homeassistant.core import HomeAssistant
from homeassistant.helpers.aiohttp_client import async_get_clientsession

from .const import DEFAULT_TIMEOUT_S

TIMEOUT = ClientTimeout(total=DEFAULT_TIMEOUT_S)
STREAM_TIMEOUT = ClientTimeout(total=None, sock_connect=DEFAULT_TIMEOUT_S, sock_read=None)


class RfmGatewayError(Exception):
    """Base error for RFM Gateway communication failures."""


class RfmGatewayConnectionError(RfmGatewayError):
    """Raised when the gateway is unreachable."""


class RfmGatewayProtocolError(RfmGatewayError):
    """Raised when the gateway response is malformed or indicates failure."""


@dataclass(slots=True)
class RfmCapabilities:
    """Gateway capabilities used to validate and send/receive RF commands."""

    supported_frequency_ranges: list[tuple[int, int]]
    supported_modulations: list[str]
    device_name: str | None = None
    supports_transmit: bool = True
    supports_receive: bool = False
    receive_frequency_hz: int | None = None
    receive_stream_path: str = "/api/rf/receive"


class RfmGatewayClient:
    """HTTP API client for an RFM Gateway."""

    def __init__(
        self,
        hass: HomeAssistant,
        base_url: str,
    ) -> None:
        """Initialize the client with Home Assistant and base URL."""
        self._hass = hass
        self._base_url = base_url.rstrip("/")

    @property
    def base_url(self) -> str:
        """Return the normalized base URL for the gateway."""
        return self._base_url

    def _headers(self) -> dict[str, str]:
        return {"Content-Type": "application/json"}

    async def async_get_capabilities(self) -> RfmCapabilities:
        """Fetch gateway capabilities and validate the payload."""
        session = async_get_clientsession(self._hass)
        url = f"{self._base_url}/api/rf/capabilities"

        try:
            async with session.get(
                url,
                headers=self._headers(),
                timeout=TIMEOUT,
            ) as resp:
                if resp.status != 200:
                    txt = await resp.text()
                    raise RfmGatewayProtocolError(
                        f"Capability request failed with HTTP {resp.status}: {txt}"
                    )

                payload = await resp.json(content_type=None)
        except TimeoutError as err:
            raise RfmGatewayConnectionError(f"Timeout while requesting {url}") from err
        except ClientError as err:
            raise RfmGatewayConnectionError(str(err)) from err

        if not isinstance(payload, dict):
            raise RfmGatewayProtocolError("Capabilities payload must be a JSON object")

        ranges = self._parse_ranges(payload.get("supported_frequency_ranges", []))
        if not ranges:
            raise RfmGatewayProtocolError("No supported_frequency_ranges provided")

        modulations_raw = payload.get("supported_modulations", ["ook"])
        if not isinstance(modulations_raw, list):
            raise RfmGatewayProtocolError("supported_modulations must be a list")

        modulations = [
            str(x).strip().lower() for x in modulations_raw if str(x).strip()
        ]
        if not modulations:
            modulations = ["ook"]

        device_name = payload.get("device_name")
        if device_name is not None:
            device_name = str(device_name)

        supports_transmit = bool(payload.get("supports_transmit", True))
        supports_receive = bool(payload.get("supports_receive", False))
        raw_rx_freq = payload.get("receive_frequency_hz")
        receive_frequency_hz: int | None = None
        if raw_rx_freq is not None:
            try:
                receive_frequency_hz = int(raw_rx_freq)
            except (TypeError, ValueError):
                receive_frequency_hz = None

        raw_stream_path = payload.get("receive_stream_path")
        receive_stream_path = (
            str(raw_stream_path).strip()
            if raw_stream_path and str(raw_stream_path).strip().startswith("/")
            else "/api/rf/receive"
        )

        return RfmCapabilities(
            supported_frequency_ranges=ranges,
            supported_modulations=modulations,
            device_name=device_name,
            supports_transmit=supports_transmit,
            supports_receive=supports_receive,
            receive_frequency_hz=receive_frequency_hz,
            receive_stream_path=receive_stream_path,
        )

    async def async_send_raw(
        self,
        *,
        frequency_hz: int,
        modulation: str,
        repeat_count: int,
        timings_us: list[int],
    ) -> None:
        """Send raw RF timings to the gateway transmit endpoint."""
        session = async_get_clientsession(self._hass)
        url = f"{self._base_url}/api/rf/transmit"
        payload: dict[str, Any] = {
            "frequency_hz": frequency_hz,
            "modulation": modulation,
            "repeat_count": repeat_count,
            "timings_us": timings_us,
        }

        try:
            async with session.post(
                url,
                json=payload,
                headers=self._headers(),
                timeout=TIMEOUT,
            ) as resp:
                if resp.status != 200:
                    txt = await resp.text()
                    raise RfmGatewayProtocolError(
                        f"Transmit failed with HTTP {resp.status}: {txt}"
                    )

                try:
                    body = await resp.json(content_type=None)
                except ValueError:
                    return

                if isinstance(body, dict):
                    ok = bool(body.get("ok", True))
                    if not ok:
                        msg = str(body.get("error", "gateway returned ok=false"))
                        raise RfmGatewayProtocolError(msg)
        except TimeoutError as err:
            raise RfmGatewayConnectionError(f"Timeout while requesting {url}") from err
        except ClientError as err:
            raise RfmGatewayConnectionError(str(err)) from err

    async def async_iter_received_signals(
        self, stream_path: str = "/api/rf/receive"
    ) -> AsyncIterator[tuple[list[int], int | None, str]]:
        """Stream received RF signals from the gateway SSE endpoint.

        Yields tuples of (signed_timings_us, frequency_hz, modulation).
        """
        session = async_get_clientsession(self._hass)
        path = stream_path if stream_path.startswith("/") else f"/{stream_path}"
        url = f"{self._base_url}{path}"

        try:
            async with session.get(
                url,
                headers={"Accept": "text/event-stream"},
                timeout=STREAM_TIMEOUT,
            ) as resp:
                if resp.status != 200:
                    txt = await resp.text()
                    raise RfmGatewayProtocolError(
                        f"Receive stream failed with HTTP {resp.status}: {txt}"
                    )

                async for raw_line in resp.content:
                    line = raw_line.decode("utf-8", errors="ignore").strip()
                    if not line or line.startswith(":"):
                        continue
                    if not line.startswith("data:"):
                        continue

                    data_str = line[5:].strip()
                    if not data_str:
                        continue
                    try:
                        event = json.loads(data_str)
                    except ValueError:
                        continue
                    if not isinstance(event, dict):
                        continue

                    raw_timings = event.get("timings_us")
                    if not isinstance(raw_timings, list) or not raw_timings:
                        continue

                    timings: list[int] = []
                    for item in raw_timings:
                        try:
                            val = int(item)
                        except (TypeError, ValueError):
                            continue
                        if val != 0:
                            timings.append(val)

                    if not timings:
                        continue

                    # Ensure alternating signed microseconds if gateway sent all-positive values
                    if all(t > 0 for t in timings):
                        timings = [
                            t if idx % 2 == 0 else -t
                            for idx, t in enumerate(timings)
                        ]

                    freq_hz: int | None = None
                    if event.get("frequency_hz") is not None:
                        try:
                            freq_hz = int(event["frequency_hz"])
                        except (TypeError, ValueError):
                            freq_hz = None

                    modulation = str(event.get("modulation", "ook")).strip().lower() or "ook"
                    yield timings, freq_hz, modulation
        except TimeoutError as err:
            raise RfmGatewayConnectionError(f"Timeout while streaming {url}") from err
        except ClientError as err:
            raise RfmGatewayConnectionError(str(err)) from err

    @staticmethod
    def _parse_ranges(raw: Any) -> list[tuple[int, int]]:
        if not isinstance(raw, list):
            return []

        parsed: list[tuple[int, int]] = []
        for item in raw:
            if not isinstance(item, (list, tuple)) or len(item) != 2:
                continue
            try:
                low = int(item[0])
                high = int(item[1])
            except TypeError, ValueError:
                continue

            if low <= 0 or high <= 0 or low > high:
                continue
            parsed.append((low, high))

        return parsed
