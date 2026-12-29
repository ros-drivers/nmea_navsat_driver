# nmea_navsat_driver for ROS 2

Turn NMEA 0183 sentences into ROS 2 position, velocity, time and heading
messages. The driver can read a serial port, listen for UDP datagrams,
connect to a TCP server or subscribe to a ROS topic. It works without GPSD.

For ROS 1, see the [Noetic branch](https://github.com/ros-drivers/nmea_navsat_driver/tree/ros1-noetic).

## Try a fix without a receiver

Use three terminals with ROS 2 and the same workspace sourced in each.
Start the driver in the first terminal.

```sh
ros2 run nmea_navsat_driver nmea_topic_driver
```

In the second terminal, wait for one fix.

```sh
ros2 topic echo --once /fix sensor_msgs/msg/NavSatFix
```

Once the subscriber is running, publish this sample in the third terminal.
Keep the single quotes so the shell passes the dollar sign through.

```sh
ros2 topic pub --once /nmea_sentence nmea_msgs/msg/Sentence '{header: {frame_id: gps}, sentence: "$GPGGA,123519.00,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*69"}'
```

The fix should have frame ID `gps`, latitude **48.1173°**, longitude
**11.516667°** and altitude **592.3 m**. GGA gives height above mean sea
level (545.4 m) and geoid separation (46.9 m). The driver adds them for
the ellipsoid height in `NavSatFix`.

## Choose an input

Run one of the following executables with
`ros2 run nmea_navsat_driver <executable>`. The table gives the defaults
when you run an executable directly.

| Executable | Input | Parameters |
| --- | --- | --- |
| `nmea_serial_driver` | Serial receiver | `port=/dev/ttyUSB0`, `baud=4800` |
| `nmea_socket_driver` | UDP listener | `ip=0.0.0.0`, `port=10110`, `buffer_size=4096`, `timeout_sec=2` |
| `nmea_tcpclient_driver` | TCP client connecting to the receiver | `ip=192.168.131.22`, `port=9001`, `buffer_size=4096` |
| `nmea_topic_driver` | `nmea_sentence` (`nmea_msgs/msg/Sentence`) | Uses the incoming header for frame ID and timestamp. |
| `nmea_topic_serial_reader` | Serial receiver | `port=/dev/ttyUSB0`, `baud=4800` |

Use the serial reader to publish raw lines on `nmea_sentence` for recording
or inspection. To decode those lines, run `nmea_topic_driver` alongside it.
Only one process should read a given serial port.

For a receiver on a different port or baud rate, set ROS parameters.

```sh
ros2 run nmea_navsat_driver nmea_serial_driver --ros-args -p port:=/dev/ttyACM0 -p baud:=115200
```

The [launch files](launch) for serial, UDP and TCP use installed
[configuration files](config). For example,
`ros2 launch nmea_navsat_driver nmea_serial_driver.launch.py` loads
`nmea_serial_driver.yaml`, which sets the port to `/dev/tty.usbserial`.
For UDP, set `ip` to the **local** address to bind. The TCP client uses
the **remote** address. Send complete lines in each UDP datagram and
terminate TCP sentences with a newline.

## Outputs

Topic names are relative to the node's namespace. The serial reader only
publishes raw sentences. The other executables decode the following data.

| Topic | Message type | Source |
| --- | --- | --- |
| `fix` | `sensor_msgs/msg/NavSatFix` | GGA by default. Set `useRMC:=true` to use RMC instead, with unknown altitude and covariance. |
| `vel` | `geometry_msgs/msg/TwistStamped` | Valid RMC, or VTG after a qualifying GGA fix in GGA mode. Linear x is east and y is north, in m/s. |
| `heading` | `geometry_msgs/msg/QuaternionStamped` | HDT heading in degrees, converted to a yaw quaternion. |
| `time_reference` | `sensor_msgs/msg/TimeReference` | Receiver UTC from the selected fix sentence when `use_GNSS_time` is false. |

- `frame_id` defaults to `gps`. A nonempty `tf_prefix` prepends the prefix
  and a slash for serial and network inputs.
- `time_ref_source` defaults to `gps`. An empty value uses the frame ID.
  `use_GNSS_time` defaults to false. Enabling it stamps GGA fixes with
  receiver time and suppresses `time_reference`. GGA has no date, so keep
  the host clock close to UTC. RMC carries its own date.
- GST supplies position error estimates for GGA covariance. The fallback
  parameters `epe_quality0`, `epe_quality1`, `epe_quality2`, `epe_quality4`,
  `epe_quality5` and `epe_quality9` default to 1000000, 4.0, 0.1, 0.02,
  4.0 and 3.0 metres respectively.

## Receiver setup and troubleshooting

Configure your receiver to send the selected fix sentence with a checksum.
The [parser](src/libnmea_navsat_driver/parser.py) accepts common prefixes
including `GP`, `GN`, `GL` and `IN`. Check the actual talker ID and sentence
type if the raw stream looks active but `fix` stays quiet.

The project's [receiver reports](https://github.com/ros-drivers/nmea_navsat_driver/tree/ros1-noetic#receiver-reports)
include the Garmin GPS 18x, Septentrio mosaic-X5 and u-blox C94-M8P.
Those reports document particular receiver configurations. Check the
enabled sentences, port permissions and baud rate on your own setup.

When [reporting a problem](https://github.com/ros-drivers/nmea_navsat_driver/issues),
include the ROS distribution, executable, parameters and receiver model.
A short, checksummed sample that reproduces the problem helps isolate
parsing from transport errors. Remove private location data and update
the checksum if you edit a sentence.
