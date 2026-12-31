# whi_qrcode_pose
Detect the QR code and estimate its position and orientation; ArUco code is supported. Advertise a topic for publishing the estimated pose that is relative to the camera, and a service for retrieving the encoded info and the offsets to the camera

User can configure params: camera_frame_id and base_frame_id to get the estimated pose relative to the base frame. Meanwhile, configure the param qrcode_to_virtual to get the virtual target pose

![qr](https://github.com/user-attachments/assets/600674ca-9912-4b00-81bb-67fa050ab329)

![aruco](https://github.com/user-attachments/assets/e9813b4f-dd35-4015-97ad-c20bf85222d2)

This package can be applied in visual guidance and pose alignment:

![align](https://github.com/xinjuezou-whi/whi_qrcode_pose/assets/72239958/f216d89c-f583-4cc9-b3e9-d8c0862a666f)

## Camera intrinsics
The accuracy of the QR code pose is mainly affected by the camera's intrinsics. Follow [OpenCV's calibration guidance](https://docs.opencv.org/4.x/dc/dbb/tutorial_py_calibration.html) to refer to the fundamental logic, or there are lots of [great tools](https://github.com/natowi/CameraCalibTools?tab=readme-ov-file) that can do the job

Once you get your camera's intrinsics, edit the "config.yaml" to record them:
```
intrinsic_projection: [385.75, 385.75, 323.12, 236.74] # focal length x, y, and optical center x, y
intrinsic_distortion: [0.1585759767469102, -0.2883614625932639, 0.0009881869634017638, 0.001072156764134769, 0.1978545667183142, 0.0, 0.0, 0.0]
```

## Dependency

```
# For Ubuntu 22.04
sudo apt update
sudo apt install libcanberra-gtk-module libcanberra-gtk3-module
```

### gcc9
```
sudo apt install gcc-9 g++-9
sudo update-alternatives --remove-all gcc
sudo update-alternatives --remove-all g++
sudo update-alternatives --install /usr/bin/gcc gcc /usr/bin/gcc-9 9
sudo update-alternatives --install /usr/bin/g++ g++ /usr/bin/g++-9 9
```

### whi_interfaces
```
cd /<your_workspace>/src
git clone -b ros2 https://github.com/xinjuezou-whi/whi_interfaces.git
```

## Advertised topic
**qrcode_pose**(geometry_msgs::msg::PoseStamped)

## Advertised service
**qrcode_pose**(whi_interfaces::srv::WhiSrvQrcode)

The argument count in the request specifies the maximum number of estimated poses for averaging. The response from the server is filled with the offset(geometry_msgs/PoseStamped) to the camera frame and the encoded contents of the QR code

An example of the average of 5:
```
ros2 service call /qrcode_pose whi_interfaces/srv/WhiSrvQrcode "{count: 5}"
```

**qrcode_activate**(std_srvs::srv::SetBool)

To toggle the activity of the detection

An example of enabling the detection:
```
ros2 service call /qrcode_activate std_srvs/srv/SetBool "{data: true}"
```

**qrcode_virtual_transform**(whi_interfaces::srv::WhiSetArray)

To set the transform from qrcode to virtual pose, a 6-dimensional array; the first three items are translation, and the last three are rotation in Euler with radian unit

An example of setting the transform from qrcode to the virtual pose:
```
ros2 service call /qrcode_virtual_transform whi_interfaces/srv/WhiSrvSetArray "{data: [0.1, 0.0, 0.0, 1.5708.0, 0.0, 0.0]}"
```

## Image source
Currently, three image sources are supported: USB CAM stream, the message of sensor_msgs::Image, and images stored in a local folder

Refer to the parameters to specify the image source

## Parameters
```
whi_qrcode_pose:
  ros__parameters:
    camera_frame_id: camera
    base_frame_id: base_link
    qrcode_to_virtual: # qrcode frame: right-hand, x towards left, y towrds up
      translation: [0.0, 0.0, 0.0] # in meters
      rotation: [0.0, 0.0, 0.0] # in radians
    transform_timeout: 0.5 # seconds
    source: device # topic/device/path/stream
    topic:
      img_topic: /whi_pgnd_inspection/color_view #/camera/color/image_raw
    device:
      cam_device: /dev/video0
    path:
      img_path: debug_images
    stream:
      url: rtsp://admin:jy100200300@192.168.254.7:554/streaming/channels/101
    frequency: 20 # Hz
    show_source_image: true
    show_detected_image: true
    activated_default: true
    intrinsic_unit: millimeter # meter
    intrinsic_projection: [592.23959, 592.54237, 320.05740, 263.84056] # focal length x, y, and optical center x, y
    intrinsic_distortion: [0.1585759767469102, -0.2883614625932639, 0.0009881869634017638, 0.001072156764134769, 0.1978545667183142, 0.0, 0.0, 0.0]
    count_to_publish: 5
    type: aruco # qr or aruco
    qr:
      marker_side_length: 0.061
    # ArUco
    aruco:
      dictionary: DICT_4X4_50
      marker_side_length: 0.165 # in meter
      min_marker_perimeter: 100 # in pixel
```

## Build
```
cd /<your_workspace>/src
git clone https://github.com/xinjuezou-whi/whi_qrcode_pose.git
cd ..
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --packages-select whi_qrcode_pose
source /<your_workspace>/install/setup.bash
```

## Demo with locally stored images
For a quick demo, change the parameter "source" to "path", edit the "image_path" with your workspace, like "/home/<your_workspace>/src/whi_qrcode_pose/debug_images/". And make sure the parameters "show_source_image" and "show_detected_image" are both enabled; then run the following command:
```
ros2 launch whi_qrcode_pose launch.py
```
