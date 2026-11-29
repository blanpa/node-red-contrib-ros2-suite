# Changelog

## Unreleased

### Added
- **TLS configuration** on the connection: Node-RED's own TLS config node supplies a CA
  certificate (company PKI) and a client certificate with its key (mutual TLS). A connection
  whose TLS configuration is missing or invalid does not connect. Handshakes that fail because
  of the CA or a missing client certificate say so.
- **ros2-lifecycle** node: state of managed nodes (`get`, `transitions`), single transitions,
  and `startup` / `reset` / `shutdown` to a target state. *Watch* adds a second output for
  state changes, including `unavailable` for a node that stopped answering.
- **ros2-diagnostics** node: `/diagnostics` per component with level changes, a name filter,
  a minimum level, stale detection and a summary output.
- Example flow *lifecycle-diagnostics*; the Docker image runs the `lifecycle_talker` demo.

### Fixed
- **ros2-action**: without *concurrent goals*, a second goal that arrived while the first was
  still waiting for its type could be sent as well.
- **ros2-subscribe**: two subscribe nodes on one topic shared the same message object, so a flow
  that changed it changed it for the other one too. Each subscriber now gets its own copy.
- **ros2-subscribe**: the queue length was sent to rosbridge also without a throttle, which makes
  rosbridge drop messages of a burst. It is now only sent together with a throttle.
- **ros2-subscribe**: a node closed by a deploy while it waited for rosapi could still log an
  error and paint a red status over its successor.
- A goal or service request that cannot be sent as JSON (a BigInt, a circular object) failed
  twice and left a phantom goal or call behind. It now fails once, with a clear message.
- `pkg/Name` and `pkg/msg/Name` are the same type when two publish nodes advertise a topic, or
  one node gets both spellings in `msg.rosType`.
- **ros2-service** and **ros2-action-server**: a server that could not advertise because another
  node provides the same name showed a green "serving" status. It now stays red with the reason
  and tries again on the next connection.
- The status showed no "retry in …" countdown after the connection to rosbridge was lost.
- The guard against `/rosapi/action_type` (crashes rosapi) also catches other spellings of the
  name, such as `rosapi/action_type`.

### Changed
- All nodes show the ROS "Nine Dots" logo as their icon in the palette and the workspace.
- The package license is now `(Apache-2.0 AND CC-BY-NC-4.0)`: the code stays Apache-2.0, the
  icon is CC BY-NC 4.0 (NonCommercial).

## 0.2.0

### Added
- **ros2-param** node: get, set, list and describe the parameters of a ROS 2 node, with
  autocomplete for node and parameter names. Whole numbers are sent as `double` when the
  parameter is one.
- **ros2-action-server** node: a flow can provide a ROS action, with feedback, cancel requests
  and the outcomes succeeded, canceled and aborted.
- **ros2-tf** node: transform lookups between frames from `/tf` and `/tf_static`, and a list of
  the frames.
- **QoS** on subscribe and publish: presets (default, sensor data, latched) or custom
  reliability, durability and depth, passed to rosbridge.
- **Stamp** on publish, service client and action client: empty `header.stamp` fields are
  filled with the system time or with ROS time from `/clock`.
- **ros2-subscribe**: *Encoding: CBOR* (compact binary frames for images, scans, point clouds)
  and an option to deliver `uint8[]` fields as `Buffer` instead of base64.
- **ros2-publish**, **ros2-service**, **ros2-action**: `Buffer` values are sent as base64, so
  binary data from file, camera or MQTT nodes can be published as it is.
- Examples: a parameter group in the turtlesim flow, and a second flow *action-server* that
  provides `/nodered/fibonacci`. The Docker setup installs `example_interfaces` for it.
- Integration tests against a real rosbridge with turtlesim (`npm run test:integration`), run
  in CI on Humble, Jazzy, Kilted and Rolling.
- ESLint, a coverage script, Node.js 24 in the test matrix, and a release workflow.

### Fixed
- Several subscribe nodes on one topic each get the throttle they are configured with. Before,
  rosbridge's shared subscription sent all of them the fastest rate.
- The editor's connection probe no longer sends the deployed token to a URL other than the one
  the connection is deployed with.
- **ros2-service** (server): requests that were open when the connection dropped are discarded
  instead of being answered on the new connection, and the number of unanswered requests is
  capped when no timeout is set.
- **ros2-action**: goals running when the node is closed are cancelled, their input messages
  are completed, and no late result reaches the closed node.
- **ros2-connection**: the socket is closed when the last node using it is removed, and a
  connection used only by the editor's autocomplete closes after a minute of inactivity.
- A second publisher of a topic that asks for a different *latch* setting now gets a warning
  instead of being ignored silently.

## 0.1.0

First version: connection, subscribe, publish, service (client and server), action and browse
nodes over rosbridge, with type detection, autocomplete, templates, validation and the
silent-topic diagnosis.
