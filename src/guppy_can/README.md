# guppy_can

Transceiver node to receive and forward CAN frames over the CAN bus to ROS and accompanying service to send frames from ROS back over the bus.

### CAN IDs

Sourced from the XML configuration file in the `can_xml` package, named CAN IDs are automatically matched and published under their assigned name (i.e. a frame with the id '0x8' will be published under `/can/CurrentState`). If no name is defined, the raw id will be published for testing (i.e. `/can/unknown/id_0xBEEF`). The ROS service `SendCAN` will only accept named CAN IDs.

### Subscribing to a CAN Topic

Each CAN ID topic publishes messages using the `CANFrame` message type from `guppy_msgs` at [guppy_msgs/msg/CANFrame.msg](../guppy_msgs/msg/CANFrame.msg), defined as,
```
uint32 can_id
uint8 len
builtin_interfaces/Time stamp
byte[] data
```

To subscribe to a CAN topic, create a subscription using the `volatile_profile` quality of service profile from [`guppy_util/quality.hpp`](../guppy_util/include/guppy_util/quality.hpp) or [`guppy_util.quality`](../guppy_util/guppy_util/quality.py). The topic name is defined as shown above, or a simple helper `guppy_util::format_can_topic(...)` is provided to create the topic name based on a numerical ID or name from [`guppy_util/can.hpp`](../guppy_util/include/guppy_util/can.hpp) or [`guppy_util.can`](../guppy_util/guppy_util/can.py). Examples in Python and C++ are below.

Python
```python
subscription = node.create_subscription(
    CANFrame,
    format_can_topic("CurrentState"),
    callback,
    volatile_profile
)

def callback(msg):
    # callback to process message
```
C++
```c++
auto subscription = node->create_subscription<guppy_msgs::msg::CANFrame>(
    guppy_util::format_can_topic("CurrentState"),
    guppy_util::quality::volatile_profile,
    [](const std::shared_ptr<guppy_msgs::msg::CANFrame> msg) {
        // callback to process message
    }
);
```

### SendCAN Service

The SendCAN service accepts a named CAN ID and an array of bytes (payload size determined by CAN bus protocol). It returns the whether or not the message was written successfully, this does NOT guarantee the frame was received or acknowledged by a device. The service is defined in the `guppy_msgs` package at [`guppy_msgs/srv/SendCAN.srv`](../guppy_msgs/srv/SendCAN.srv) as,
```
string name
byte[] data
---
bool success
```

To call the SendCAN service, format a request and make an asynchronous call as shown in the [ROS2 tutorial](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Cpp-Service-And-Client.html#write-the-client-node). Ensure you use the `volatile_profile` quality of service profile from [`guppy_util/quality.hpp`](../guppy_util/include/guppy_util/quality.hpp) or [`guppy_util.quality`](../guppy_util/guppy_util/quality.py). Here are examples in Python and C++.

Python
```python
client = node.create_client(SendCAN, 'send_can', volatile_profile)

request = SendCAN.Request()
request.name = "LEDBrightness"
request.data = [0x3F, 0x00, 0x00, 0x00]

future = client.call_async(request)
rclpy.spin_until_future_complete(node, future)

response = future.result()
print(response.success, response.written)
```
C++
```c++
auto client = node->create_client<guppy_msgs::srv::SendCAN>("send_can", guppy_util::quality::volatile_profile);

auto request = std::make_shared<guppy_msgs::srv::SendCAN::Request>();
request->name = "LEDBrightness";
request->data = {0x3F, 0x00, 0x00, 0x00};

auto future = client->async_send_request(request);
if (rclcpp::spin_until_future_complete(node, future) == rclcpp::FutureReturnCode::SUCCESS) {
    auto response = future.get();
    std::cout << (response->success ? "true" : "false") << std::endl;
}
```

### CAN Bus Protocol Extensions

There are multiple CAN bus protocol extensions ([info](https://en.wikipedia.org/wiki/CAN_FD)) but `guppy_can` only supports CAN 2.0 (8 bytes of data) and CAN with Flexible Data Rate (up to 64 bytes of data). Both protocols must use the Extended Frame Format defined in CAN 2.0B (29-bit identifier).

Support for CAN with Flexible Data Rate must be enabled using a CMake build option at compile-time. To enable this feature build `guppy_util` with the `ENABLE_CAN_FD` option set to `ON`,
```
colcon build --packages-select guppy_can guppy_util --cmake-args -DENABLE_CAN_FD=ON
```
Remember CAN with Flexible Data Rate expects the interface to have a maximum transmission unit of 72 bytes, CAN 2.0 expects an MTU of 16 bytes. If the interface is misconfigured an exception is thrown.

If you are having unexpected behavior with CAN protocol selection, tack on `--cmake-clean-cache` to the build command to ensure the original option is unset. It will default to `OFF` if the option has not been set.

### Interface Selection

The default interface is set to `can0` which will be set when no `interface` parameter is defined. The `interface` parameter can be changed in the [launch file](./launch/core.xml) or when calling `ros2 run`.
```
ros2 run can_driver can_transceiver --ros-args -p interface:=can0
```

### Testing

To run and view test-results use the following commands,
```
colcon test --packages-select guppy_can
colcon test-result --test-result-base build/guppy_can/test_results --all --verbose
```

If you do not configure the CAN network interface, expect the tests under `test_guppy_can` to fail. `test_guppy_can_fake` should always pass. 

### Network Interface

In order to use Linux [`socketcan` package](https://www.kernel.org/doc/html/latest/networking/can.html) you have to configure a network interface. Remember to set an appropriate maximum transmission unit size depending on the CAN protocol extension you use. There is a shell script to set up a `vcan` network using `modprobe` at [/util/setup_vcan.sh](../../util/setup_vcan.sh) using the interface name `can0` and an MTU of 16.

You can verify the link is setup using,
```
ip link show can0
```
Modify the MTU using,
```
sudo ip link set can0 down
sudo ip link set can0 mtu 72
sudo ip link set can0 up
```
