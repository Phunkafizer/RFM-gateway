<p align="center">
  <a href="https://github.com/Phunkafizer/RFM-gateway/releases"><img src="https://img.shields.io/github/v/release/Phunkafizer/RFM-gateway?display_name=tag&sort=semver&style=flat-square" alt="Release"></a>
  <a href="https://github.com/Phunkafizer/RFM-gateway/releases"><img src="https://img.shields.io/github/downloads/Phunkafizer/RFM-gateway/total?style=flat-square" alt="Downloads"></a>
  <a href="#licensing"><img src="https://img.shields.io/badge/license-MIT%20%7C%20CERN--OHL--S--2.0%20%7C%20CC%20BY--SA%204.0-blue?style=flat-square" alt="Licenses"></a>
  <a href="https://github.com/Phunkafizer/RFM-gateway/commits/main"><img src="https://img.shields.io/github/last-commit/Phunkafizer/RFM-gateway?style=flat-square" alt="Last Commit"></a>
</p>

# RFM Gateway

RFM Gateway is a radio-to-WiFi bridge that connects HopeRF radio modules to an
ESP8266. It can receive RF data and forward it to your WiFi network, and it can
also send RF commands from HTTP or MQTT inputs.

Project description:
https://www.seegel-systeme.de/2023/09/15/rfm-wifi-gateway-a-radio-to-wifi-bridge/

Home Assistant forum:
https://community.home-assistant.io/t/rfm-gateway-a-sub-ghz-bridge-to-home-assistant/982886

## Highlights

- USB-C for power, flashing, and UART access
- Integrated USB programmer (no extra external programmer required)
- SMA antenna connector for the radio module
- Optional 0.96 inch I2C OLED support
- I2C and 1-wire extension headers

## Firmware capabilities

- 433 MHz RC pulse gateway (receive and transmit)
- 868 MHz sensor gateway (for supported sensor families)
- 868 MHz FS20 gateway
- MAX! CUL emulation (`maxcul`) over TCP port 2323
- Home Assistant integration via MQTT discovery

## Typical applications

- Bring wireless weather sensors into WiFi and MQTT
- Control RF sockets and remote controls
- Bridge RF nodes into home automation systems

## Repository structure

- [Firmware/](Firmware/): PlatformIO firmware project and web UI
- [custom_components/rfm_gateway/](custom_components/rfm_gateway/): Home Assistant custom integration
- [PCB/](PCB/): hardware design files
- [assets/](assets/): screenshots and images

## MAX! via CUL application

With an 868 MHz RFM69 or RFM69H module, select **maxcul (MAX! via CUL)** in
the firmware web UI and save. Its default frequency is 868.300 MHz; adjust the
RX threshold if necessary (the MAX! application allows down to -105 dBm).

The application listens on **TCP port 2323**. In
[MAX! via CUL](https://github.com/thnow/MAX-via-Cul), configure the gateway's
hostname or IP and port 2323. This is separate from the HTTP-based RFM Gateway
integration below, and does not require MQTT. Pair each MAX! device in MAX! via
CUL; receiving its radio traffic alone does not register it in Home Assistant.
Do not run the RaspyRFM gateway with the same controller address at the same
time.

The supported CUL commands are `V`, `X`, `Xhh`, `Zr`, `ZaXXXXXX`,
`ZwXXXXXX`, `Zs<hex>`, `Zf<hex>` and the compatibility no-op `T01`.
Received frames are sent as `Z<hex>\r\n`, including the length byte and without
the RF CRC. RSSI is appended only for clients that enable it with `X21`.
`Zs` uses a one-second wake-up preamble; `Zf` and automatic ACKs use a short
preamble. `Za`/`Zw` follow culfw's automatic-ACK rules and report transmitted
ACKs as Z-lines. `000000` disables the corresponding ACK address.

TCP input and transmit queues are bounded. Slow clients are disconnected
instead of blocking radio processing. `X` reports a bounded airtime budget
(900 credits of 10 ms, refilling one credit per second); exhausted budget is
reported as `LOVF`. The listener and its clients close when switching to
another application. TCP is unencrypted and unauthenticated: use a trusted
local network and do not expose port 2323 to the internet.

Hardware-independent protocol tests are in
[Firmware/test/maxcul/test_protocol.cpp](Firmware/test/maxcul/test_protocol.cpp).
On a host with a C++17 compiler, run from the firmware directory:

```sh
g++ -std=c++17 -Wall -Wextra -Werror test/maxcul/test_protocol.cpp -o maxcul-test
./maxcul-test
```

## Home Assistant custom integration

The RFM Gateway integration connects Home Assistant directly to the gateway's
local HTTP API and provides native Home Assistant `radio_frequency` transmitter
and receiver entities. MQTT is not required for this integration.

### Requirements

- Home Assistant 2026.5.0 or newer
- A gateway reachable from Home Assistant over the local network
- Firmware exposing `GET /api/rf/capabilities`, `POST /api/rf/transmit`, and
  (for RF reception) the Server-Sent Events stream `GET /api/rf/receive`
  (implemented by the RC pulse application in this repository and by RaspyRFM's
  `rcpulsegw.py`)
- A radio module and antenna suitable for the devices you want to control

Compatibility depends on the firmware's RF API, not only its version number.
Check `http://<gateway-host>/api/rf/capabilities` for a JSON response containing
`supported_frequency_ranges` and `supported_modulations` (and optionally
`supports_transmit`, `supports_receive`, `receive_frequency_hz`, and
`receive_stream_path` for reception support). Replace `<gateway-host>` with the
gateway's hostname or IP address; include the port if it is not 80.

### Installation

The repository can be added by link; being listed in the default catalog is not
required.

**Home Assistant 2026.11 and newer (Marketplace):**

1. Open **Settings > Marketplace > Add from link**.
2. Enter `https://github.com/Phunkafizer/RFM-gateway`.
3. Connect GitHub if prompted, and select **Integration** if asked for the type.
4. Open **RFM Gateway**, select **Install**, and continue with its setup flow.

**Home Assistant 2026.5 through 2026.10 (HACS):**

1. Install [HACS](https://www.hacs.xyz/docs/use/) if it is not already installed.
2. In HACS, open **Custom repositories** and add
   `https://github.com/Phunkafizer/RFM-gateway` with category **Integration**.
3. Download **RFM Gateway** and restart Home Assistant.
4. Open **Settings > Devices & services > Add integration**, then search for
   **RFM Gateway**.

**Manual installation:**

1. Copy the complete [custom_components/rfm_gateway/](custom_components/rfm_gateway/)
   folder into `<config>/custom_components/rfm_gateway/`, where `<config>` is
   the Home Assistant configuration directory.
2. Restart Home Assistant.
3. Open **Settings > Devices & services > Add integration** and select
   **RFM Gateway**.

When installing a release, make sure it contains the root-level
`custom_components/rfm_gateway/` folder and `hacs.json`. Older firmware-only
releases may not contain this layout.

### Configuration

Gateways advertising the matching `_http._tcp.local.` service and RF API
properties can be discovered automatically. Open **Settings > Devices &
services**, select the discovered gateway, and confirm setup.

For manual setup, enter:

| Setting | Description |
| --- | --- |
| Host | Gateway hostname or IP address, without `http://` or an API path |
| Port | HTTP API port; defaults to `80` |

Setup queries the gateway's capabilities before creating the integration.
No MQTT credentials or HTTP authentication settings are required.

### Supported functions and limitations

- Creates a radio frequency transmitter entity (`RadioFrequencyTransmitterEntity`)
  for each gateway reporting transmit support (`supports_transmit`, default `true`).
- Creates a radio frequency receiver entity (`RadioFrequencyReceiverEntity`)
  for each gateway reporting receive support (`supports_receive: true`).
- Sends raw RF commands through the gateway's HTTP transmit endpoint
  (`POST /api/rf/transmit`).
- Streams received raw OOK RF frames in real time over Server-Sent Events
  (`GET /api/rf/receive`, signed microsecond timings) into Home Assistant's
  `radio_frequency` platform with automatic reconnect backoff.
- Uses frequency ranges and modulations reported by the gateway.
- Can be used by compatible Home Assistant RF device integrations and tools
  such as [Radio Tools](https://github.com/Phunkafizer/ha-radio-tools); it does
  not automatically create device entities for every nearby RF device.
- Protocol-specific sensor decoding and MQTT discovery remain separate firmware
  features; this integration forwards raw RF signals directly to Home Assistant.
- Communication uses unencrypted local HTTP. Keep the gateway on a trusted
  network and do not expose its API to the internet.
- The transmitter becomes unavailable after a failed transmission and becomes
  available again after a successful transmission; the receiver tracks the
  live SSE stream connection state. Neither entity is periodically polled.

### Troubleshooting

- **Cannot connect:** check the hostname/IP, HTTP port, gateway power, and network
  access from the machine running Home Assistant.
- **Invalid response:** check the capabilities URL above and ensure the firmware
  exposes the required RF API with valid capability data.
- **Transmit failure or unsupported modulation:** verify the gateway's reported
  capabilities and the radio module, antenna, and target-device protocol.
- **Not discovered:** add the gateway manually. Multicast discovery may not work
  across VLANs or routed networks.

For integration errors, check Home Assistant's logs under **Settings > System >
Logs** and report problems in the
[issue tracker](https://github.com/Phunkafizer/RFM-gateway/issues).

### Updates and removal

Install integration updates through Marketplace or HACS and restart Home
Assistant when prompted. For manual installations, replace the integration
folder with the new version and restart.

To remove a gateway, open its entry under **Settings > Devices & services** and
delete it. To remove the integration's files, also uninstall it in Marketplace
or HACS, or delete `<config>/custom_components/rfm_gateway/` for a manual
installation, then restart Home Assistant.

## Licensing

This repository uses a split-license model:

- Software/Firmware code: MIT, see [LICENSE](LICENSE)
- Hardware design files: CERN-OHL-S-2.0, see [LICENSE-HARDWARE](LICENSE-HARDWARE)
- Documentation and media assets: CC BY-SA 4.0, see [LICENSE-DOCS](LICENSE-DOCS)

### Preview

![RFM Gateway hardware](assets/DSC_0484.jpg)
![Home Assistant view](assets/HA%20RFM%20433.png)
![Web UI view](assets/webUI%20RFM%20433.png)
