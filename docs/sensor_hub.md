# Sensor Hub

A sensor node for ESP32 boards that takes its values from other devices on the Wi-Fi network instead of from sensors wired to it. Anything that can send an HTTP request (Home Assistant, a script, an ESPHome device, a PC) can push values to it, and MeshCore clients read them over the mesh like any other sensor: telemetry, min/max/avg history, and alerts.

## Building

Set the Wi-Fi network with the same build flags as the Wi-Fi companion firmware, `WIFI_SSID` and `WIFI_PWD`, for example in `platformio.local.ini`, and build the `..._sensor_hub` environment of your board (`Xiao_S3_WIO_sensor_hub`).

| Build flag | Default | |
|---|---|---|
| `WIFI_SSID`, `WIFI_PWD` | | Wi-Fi network to join |
| `PUSH_API_TOKEN` | none | When set, every request needs the header `Authorization: Bearer <token>` |
| `NTP_SERVER` | `pool.ntp.org` | Sets the clock once Wi-Fi is up |

The hub is found at `meshcore_<node name>.local` (mDNS), so after `set name Garage Hub` it is `meshcore_GarageHub.local`.

## Pushing values

`POST /api/metrics` with `Content-Type: application/json` and one value, or an array of them:

```bash
curl -X POST http://meshcore_GarageHub.local/api/metrics \
  -H 'Content-Type: application/json' \
  -d '[{"device":"livingroom","type":"temperature","value":21.4},
       {"device":"livingroom","type":"humidity","value":48}]'
```

- `device`: up to 23 printable characters, no spaces or `=`. Each device gets its own telemetry channel the first time it pushes, from channel 18 up (channel 1 is the hub itself, 2-17 are kept for sensors wired to it). The channel is saved, so it stays the same across reboots.
- `type`: one of the Cayenne LPP types below. A device has one value of each type; to report two temperatures, push them as two devices.
- `value`: a number within the type's range. It is rounded to the type's resolution.

| `type` | Range | Resolution |
|---|---|---|
| `temperature` | -3276.7 to 3276.7 °C | 0.1 |
| `humidity` | 0 to 127.5 % | 0.5 |
| `pressure` | 0 to 6553.5 hPa | 0.1 |
| `voltage` | -327.67 to 327.67 V | 0.01 |
| `current` | -32.767 to 32.767 A | 0.001 |
| `power` | 0 to 65535 W | 1 |
| `energy` | 0 to 4294967 kWh | 0.001 |
| `distance` | 0 to 4294967 m | 0.001 |
| `altitude` | -32768 to 32767 m | 1 |
| `luminosity` | 0 to 65535 lux | 1 |
| `direction` | 0 to 65535 ° | 1 |
| `frequency` | 0 to 4294967040 Hz | 1 |
| `concentration` | 0 to 65535 ppm | 1 |
| `generic` | 0 to 4294967040 | 1 |
| `analog_in`, `analog_out` | -327.67 to 327.67 | 0.01 |
| `percentage`, `presence`, `switch`, `digital_in`, `digital_out` | 0 to 255 | 1 |

| Response | |
|---|---|
| `202 OK` | taken |
| `400 Err - bad device`, `unknown type`, `bad value` | nothing in the request was taken |
| `401 Err - unauthorized` | `PUSH_API_TOKEN` is set and the header is missing or wrong |
| `503 Err - busy, try again` | too many values waiting, retry shortly |

A value that isn't pushed again for 15 minutes is left out of telemetry. Values are not saved: after a reboot a device shows up again on its next push. The hub keeps up to 16 devices with 32 values between them.

## Sending an alert

`POST /api/alert` sends a text alert, like a sensor's own alerts, to the contacts allowed to receive alerts (admin logins, by default):

```bash
curl -X POST http://meshcore_GarageHub.local/api/alert \
  -H 'Content-Type: application/json' \
  -d '{"text":"Garage door opened","priority":"high"}'
```

`priority` is `low` (default) or `high`. The text is UTF-8, without control characters other than tab and newlines (`400 Err - bad text`), and is cut to 160 bytes. `503` means the previous alert of that priority is still being sent.

## Reading the values

Log in to the hub from a MeshCore client with the admin or read-only password and request telemetry. Pushed values need a role that can see environment data, so guest logins only see the hub's own channel 1. The hub records each value every 5 minutes for 24 hours, for min/max/avg requests.

On the hub's CLI, `metrics` lists the devices and their latest values, and `metrics clear` forgets all devices and their channels; see [CLI Commands](./cli_commands.md#sensor-hub).
