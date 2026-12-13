# nmea_navsat_driver

Use this ROS 1 package to bring GNSS data into a robot over serial, UDP, or
a ROS topic. For ROS 2, see the [ros2 branch](https://github.com/ros-drivers/nmea_navsat_driver/tree/ros2).

## Choose a node

| Input | Node | Output |
| --- | --- | --- |
| A receiver on a serial port | [`nmea_serial_driver`](#nmea_serial_driver) | Position, velocity, heading, and time |
| A receiver sending UDP datagrams | [`nmea_socket_driver`](#nmea_socket_driver) | Position, velocity, heading, and time |
| A recorded bag or an existing `nmea_sentence` publisher | [`nmea_topic_driver`](#nmea_topic_driver) | Position, velocity, heading, and time |
| A serial receiver whose raw data you want to record | [`nmea_topic_serial_reader`](#nmea_topic_serial_reader) | Raw NMEA sentences |

### nmea_serial_driver

Connect the receiver and source your ROS workspace. Set the serial port and
baud rate to match the receiver, then check the fix with `rostopic echo /fix`.

```bash
roslaunch nmea_navsat_driver nmea_serial_driver.launch port:=/dev/ttyUSB0 baud:=38400
```

| Private parameter | Default | Description |
| --- | --- | --- |
| `~port` | `/dev/ttyUSB0` | Serial device path |
| `~baud` | `4800` | Serial baud rate |
| `~frame_id` | `gps` | Receiver frame. ROS adds `tf_prefix` when configured. |

The node also takes the [shared driver parameters](#shared-driver-parameters).
If the receiver sends RMC for position, pass `useRMC:=true` to the launch file.

### nmea_socket_driver

Configure the receiver to send UDP datagrams to this host. Each datagram can
contain one or more ASCII NMEA sentences separated by newlines.

```bash
rosrun nmea_navsat_driver nmea_socket_driver _port:=10110
```

| Private parameter | Default | Description |
| --- | --- | --- |
| `~ip` | `0.0.0.0` | Local IPv4 bind address |
| `~port` | `10110` | Local UDP port |
| `~timeout_sec` | `2` | Maximum wait for data before checking for shutdown, in seconds |
| `~frame_id` | `gps` | Receiver frame. ROS adds `tf_prefix` when configured. |

The node also takes the [shared driver parameters](#shared-driver-parameters).

### nmea_topic_driver

Start this node to decode data replayed from a bag or received from a ROS
publisher.

```bash
rosrun nmea_navsat_driver nmea_topic_driver
```

| Subscribed topic | Message type | Description |
| --- | --- | --- |
| `nmea_sentence` | `nmea_msgs/Sentence` | One NMEA sentence per message. The node uses the incoming frame ID and stamp, with current ROS time as a fallback for a zero stamp. |

The node takes the [shared driver parameters](#shared-driver-parameters).
It obtains the receiver frame from the message header.

### nmea_topic_serial_reader

Use this node to publish and record the raw stream. You can run
`nmea_topic_driver` alongside it to decode the stream through ROS while
the serial reader owns the port.

```bash
rosrun nmea_navsat_driver nmea_topic_serial_reader _port:=/dev/ttyUSB0 _baud:=38400
```

| Private parameter | Default | Description |
| --- | --- | --- |
| `~port` | `/dev/ttyUSB0` | Serial device path |
| `~baud` | `4800` | Serial baud rate |
| `~frame_id` | `gps` | Receiver frame in the outgoing header. ROS adds `tf_prefix` when configured. |

The reader publishes one `nmea_msgs/Sentence` on `nmea_sentence` for each
ASCII line it reads, stamped with the ROS reception time.

## Supported NMEA sentences

The three decoding nodes check the checksum before parsing. Supported sentence prefixes are
`$GP`, `$GN`, `$GL`, and `$IN`.
For example, `$GNGGA` contains a GGA sentence.

| Sentence | How the driver uses it |
| --- | --- |
| GGA | Provides the default position fix, with altitude above the ellipsoid. The driver estimates covariance from horizontal dilution of precision (HDOP) and position error estimates. |
| GST | Supplies the standard deviations used for subsequent GGA fixes. |
| RMC | Provides velocity when valid. With `~useRMC` enabled, it also provides the position fix. RMC fixes have `NaN` altitude and unknown position covariance. |
| VTG | Provides velocity in GGA mode after a valid GGA fix. |
| HDT | Provides true heading in degrees. The driver publishes a quaternion for nonzero headings. |

## Topics published by the decoding nodes

These topics are relative to the node namespace. Check `fix.status.status`
before using a position fix.

| Topic | ROS 1 message | Source |
| --- | --- | --- |
| `fix` | `sensor_msgs/NavSatFix` | GGA by default, or RMC with `~useRMC` |
| `vel` | `geometry_msgs/TwistStamped` | Valid RMC, or VTG with a valid GGA fix in GGA mode |
| `heading` | `geometry_msgs/QuaternionStamped` | HDT |
| `time_reference` | `sensor_msgs/TimeReference` | Valid UTC time from the selected position sentence, when `~use_GNSS_time` is disabled |

## Shared driver parameters

These private parameters apply to `nmea_serial_driver`, `nmea_socket_driver`,
and `nmea_topic_driver`.

| Private parameter | Default | Description |
| --- | --- | --- |
| `~useRMC` | `False` | Use RMC position fixes and disable GGA and VTG processing when enabled. |
| `~use_GNSS_time` | `False` | Stamp fixes with GNSS time and omit the `time_reference` topic. Velocity and heading use reception time. |
| `~time_ref_source` | Receiver frame ID | Source field in `time_reference`. The serial launch file sets it to `gps` by default. |
| `~epe_quality0` | `1000000` | Estimated position error in meters for an invalid or unknown GGA fix quality |
| `~epe_quality1` | `4.0` | Estimated position error for standard positioning |
| `~epe_quality2` | `0.1` | Estimated position error for differential GPS |
| `~epe_quality4` | `0.02` | Estimated position error for fixed RTK |
| `~epe_quality5` | `4.0` | Estimated position error for float RTK |
| `~epe_quality9` | `3.0` | Estimated position error for a WAAS fix |

The position error defaults are used when a receiver estimate is unavailable.

## Try a fix without a receiver

Start `roscore` and `nmea_topic_driver`. With only this driver publishing
`/fix`, run `rostopic echo -n 1 /fix` in one terminal. In another terminal,
publish a GGA sentence from the [test log](test/logs/nmea.log).

```bash
rostopic pub -1 /nmea_sentence nmea_msgs/Sentence '{header: {frame_id: gps}, sentence: "$GNGGA,092542.00,4846.4008666,N,00854.7249096,E,4,12,0.47,419.166,M,47.535,M,0.0,0000*66"}'
```

The fix should have a latitude of about 48.77335 degrees and a frame ID of
`gps`.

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
- If no fixes arrive, check the baud rate, sentence prefix, checksum, and selected
  fix sentence. Use `rostopic echo /nmea_sentence` with the serial reader
  to inspect the raw data.
- When [reporting an issue](https://github.com/ros-drivers/nmea_navsat_driver/issues),
  include the node, ROS distribution, receiver model, parameters, and a
  sample sentence that reproduces the problem. NMEA logs can reveal locations.
