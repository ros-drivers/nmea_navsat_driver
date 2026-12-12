# nmea_navsat_driver

This ROS 1 package reads NMEA sentences from a GNSS receiver over a serial
port, a UDP socket, or a ROS topic. It publishes position, velocity, heading,
and time data without requiring a GPSD daemon. For ROS 2, see the
[ros2 branch](https://github.com/ros-drivers/nmea_navsat_driver/tree/ros2).

## Quick start

With your ROS environment sourced, use the
[serial launch file](launch/nmea_serial_driver.launch) to read GGA sentences.
Set the device path and baud rate to match your receiver.

```bash
roslaunch nmea_navsat_driver nmea_serial_driver.launch port:=/dev/ttyUSB0 baud:=38400
```

In another terminal, run `rostopic echo /fix`. If your receiver sends RMC
instead of GGA, add `useRMC:=true` to the launch command.

### Try the topic driver without a receiver

Stop any other driver publishing to `/fix`. With `roscore` running, start
the topic driver and listen for one fix in separate terminals.

```bash
rosrun nmea_navsat_driver nmea_topic_driver
```

```bash
rostopic echo -n 1 /fix
```

In a third terminal, publish a GGA sentence from the
[test log](test/logs/nmea.log). The resulting fix should have a latitude
of about 48.77335 degrees and a frame ID of `gps`.

```bash
rostopic pub -1 /nmea_sentence nmea_msgs/Sentence '{header: {frame_id: gps}, sentence: "$GNGGA,092542.00,4846.4008666,N,00854.7249096,E,4,12,0.47,419.166,M,47.535,M,0.0,0000*66"}'
```

## Nodes

| Node | Input | Output |
| --- | --- | --- |
| `nmea_serial_driver` | ASCII lines from a serial port | Parsed topics below |
| `nmea_socket_driver` | One or more newline-separated sentences per UDP datagram | Parsed topics below |
| `nmea_topic_driver` | One sentence per `nmea_sentence` message (`nmea_msgs/Sentence`) | Parsed topics below |
| `nmea_topic_serial_reader` | ASCII lines from a serial port | Raw `nmea_sentence` messages (`nmea_msgs/Sentence`) stamped at read time |

To record raw sentences while processing them, run `nmea_topic_serial_reader`
and `nmea_topic_driver` together. Only the reader should open the serial port.
The topic driver takes the frame ID and reception time from the incoming
header, using the current ROS time if the stamp is zero.

For a receiver sending UDP packets to port 10110 on this host, run the
socket driver instead.

```bash
rosrun nmea_navsat_driver nmea_socket_driver _port:=10110
```

## Parsed topics

The drivers check the checksum before parsing each sentence. The
[parser](src/libnmea_navsat_driver/parser.py) accepts talker IDs `GP`,
`GN`, `GL`, and `IN`.

| Topic | ROS 1 message | When published |
| --- | --- | --- |
| `fix` | `sensor_msgs/NavSatFix` | GGA by default, or RMC with `~useRMC` enabled. Check `status.status` for a valid fix. |
| `vel` | `geometry_msgs/TwistStamped` | Valid RMC in either mode, or VTG while the latest GGA fix is valid in GGA mode. |
| `heading` | `geometry_msgs/QuaternionStamped` | HDT heading as a quaternion. The driver currently skips a heading of zero. |
| `time_reference` | `sensor_msgs/TimeReference` | Valid UTC time from the selected fix sentence when `~use_GNSS_time` is disabled. |

GGA fixes include ellipsoid altitude and use HDOP and position error
estimates to calculate covariance. GST sentences supply standard deviations
for subsequent GGA fixes. RMC fixes have `NaN` altitude and unknown covariance.

## Private parameters

| Parameter | Default | Applies to |
| --- | --- | --- |
| `~port` | `/dev/ttyUSB0` | Serial driver and serial reader device path |
| `~baud` | `4800` | Serial driver and serial reader baud rate |
| `~ip` | `0.0.0.0` | Socket driver local IPv4 bind address |
| `~port` | `10110` | Socket driver local UDP port |
| `~timeout_sec` | `2` | Socket driver wait interval in seconds before checking for shutdown |
| `~frame_id` | `gps` | Serial driver, serial reader, and socket driver frame ID, prefixed by `tf_prefix` if set |

The three drivers that publish parsed topics also accept these parameters.
The `~epe_quality` parameters give the default position error in meters for
each GGA fix quality when receiver estimates are unavailable.

| Parameter | Default | Effect |
| --- | --- | --- |
| `~useRMC` | `False` | Use RMC for fixes and disable GGA and VTG processing when enabled. |
| `~use_GNSS_time` | `False` | Stamp fixes with GNSS time and disable `time_reference`. Velocity and heading keep the reception time. |
| `~time_ref_source` | Frame ID | Set the source in `time_reference`. The serial launch file sets this to `gps` by default. |
| `~epe_quality0` | `1000000` | Invalid or unknown fix quality |
| `~epe_quality1` | `4.0` | Standard positioning |
| `~epe_quality2` | `0.1` | Differential GPS |
| `~epe_quality4` | `0.02` | RTK fixed |
| `~epe_quality5` | `4.0` | RTK float |
| `~epe_quality9` | `3.0` | WAAS |

## Receiver reports

These reports cover specific configurations. Check which sentences are
enabled on your receiver.

| Receiver | Reported use |
| --- | --- |
| Venus634LPx | GGA and RMC, SBAS |
| Garmin GPS 18x | GGA and RMC, SBAS |
| Septentrio mosaic-X5 | [GGA and RMC setup](https://msadowski.github.io/rtk-plug-n-play-with-septentrio/), SBAS |
| u-blox C94-M8P | [Covariance estimation tests](https://github.com/ros-drivers/nmea_navsat_driver/pull/46) |
| GlobalSat BU-353S4 | [Handling serial decoding errors at startup](https://github.com/ros-drivers/nmea_navsat_driver/pull/116) |

## Troubleshooting

- If the serial port fails to open, check the device path, access permissions
  (often the `dialout` group on Linux), and whether another process has it open.
- If no fixes arrive, check the baud rate, talker ID, checksum, and selected
  fix sentence. Use `rostopic echo /nmea_sentence` with the serial reader
  to inspect the raw data.
- When [reporting an issue](https://github.com/ros-drivers/nmea_navsat_driver/issues),
  include the node, ROS distribution, receiver model, parameters, and a
  sample sentence that reproduces the problem. NMEA logs can reveal locations.
