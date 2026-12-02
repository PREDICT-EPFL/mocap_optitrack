# ROS Nodes for NaturalPoint Optitrack Motion Capture System

A ROS package for extracting streaming information from Optitrack system and publishing rigid-body and free marker information.

This has been tested in the EPFL Predict setup with Motive 3.0.1 and ROS2 Humble.


---
## Installation and Setup
Clone this repository to your ROS `[ROS_WS]/src` folder and then run `catkin_make` to build the package.

### ROS Configuration
Modify the `mocap_optitrack/config/mocap.yaml` configuration file. The `optitrack_config` parameters in this file are currently set for the EPFL Predict setup. Set `free_markers` to `true` if you want all unlabeled markers (not belonging to rigid bodies) to be published. Define a new rigid-body for each rigid-body that is being tracked by the Optitrack system that you want published. The number corresponds to the `Streaming ID` value set in the Motive software for the particular asset. The remaining parameters for each rigid-body specify the ROS topic name information.

### Tracking health
Each rigid body can also publish a `mocap_optitrack/RigidBodyHealth` message (see `msg/RigidBodyHealth.msg`) on
**every** frame Motive streams it, including frames where tracking is lost (the pose topics publish nothing then,
so their last value is stale). It is enabled per body by setting a `health` topic:

```yaml
rigid_bodies:
    '1':
        pose: optitrack/drone/pose
        health: optitrack/drone/health
        health_expected_markers: 5         # markers in the Motive asset, only reported            [0 = unknown]
        health_max_mean_error: 0.005       # m, healthy needs Motive's mean marker error <= this   [0.005]
        health_min_markers: 0              # healthy needs at least this many markers seen          [0 = off]
        health_max_residual: 1.0           # m, healthy needs every marker residual <= this         [1.0 = off]
        health_min_frames_since_lost: 0    # healthy needs this many tracked frames since re-acquiring [0 = off]
```

Published fields: `tracking_valid` (Motive's flag), `markers_seen` / `markers_expected`, `mean_error` [m],
`max_residual` [m], `frames_since_lost`, `frame_number` (a jump > 1 means dropped packets) and
`healthy = tracking_valid && mean_error <= health_max_mean_error && markers_seen >= health_min_markers
&& max_residual <= health_max_residual && frames_since_lost >= health_min_frames_since_lost`.
Only `health` is required; the other keys default to the values in brackets.

### Motive:Tracker Configuration
Create any assets in the scene that you want to stream information for.

Enable `Broadcast Frame Data`

Under `View -> Data Streaming Pane` make sure `Local Interface` is set to the IP address of the computer running Motive:Tracker corresponding to the network that is used to share the data stream.

Enable `Rigid Bodies` and `Unlabeled Markers`

Set `Transmission Type` to `Multicast`

Ensure the `Command Port`, `Data Port`, and `Multicast Interface` match the values in the `mocap_optitrack/config/mocap.yaml` configuration file.

---
### Use
Run the mocap ROS node by:
```
roslaunch mocap_optitrack mocap.launch
```
