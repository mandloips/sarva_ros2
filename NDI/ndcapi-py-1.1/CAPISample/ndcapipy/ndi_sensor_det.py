# ndi_sensor_det.py
# NDI Aurora tracking with ROS 2 TCP output

import argparse
from time import sleep
import socket
import json
import logging

from ndtrack.ndtracker.NDCAPITracker import NDCAPITracker
from ndtrack.ndtracker.NDAurora import NDAurora
from ndtrack.ndtracker.NDPolaris import NDPolaris
from ndtrack.ndtracker.NDVega import NDVega
from ndtrack.ndtracker.NDSpectra import NDSpectra


# ------------------------------------------------------------
# ROS 2 TCP communication
# ------------------------------------------------------------

def send_to_ros(sock, positions, rotations):
    """Send tracked NDI poses to the ROS 2 TCP receiver."""

    payload = {
        "positions": positions,
        "rotations": rotations,
        "type": ["tracked"] * len(positions)
    }

    message = json.dumps(payload) + "\n"

    sock.sendall(message.encode("utf-8"))


# ------------------------------------------------------------
# NDI data handler
# ------------------------------------------------------------

class DataHandler:
    def __init__(self, ros_socket):
        self._name = "Data Handler"
        self.ros_socket = ros_socket

    def on_data_frame(self, tracker):
        """Callback called for every NDI tracking data frame."""

        with tracker.data_lock:

            print(
                f"{self._name}: Frame {tracker.frame_num}: "
                f"{tracker.num_tools} Tools"
            )

            positions = []
            rotations = []

            for i, tool in enumerate(tracker.tools, 1):

                print(f"RB_{i}: {tool}")

                # status=0x01 means the tool is currently tracked.
                # Untracked tools keep their slot with NaN values, so ROS
                # always gets one entry per sensor in the same order and
                # knows WHICH sensor is missing (shape sensing uses this).
                if tool.status != 1:
                    positions.append([float('nan')] * 3)
                    rotations.append([float('nan')] * 4)
                    continue

                pose = tool.data

                ndi_rot = pose.rot.data
                ndi_pos = pose.pos.data

                rotation = [ float(ndi_rot[1]), # qx
                            float(ndi_rot[2]), # qy
                            float(ndi_rot[3]), # qz
                            float(ndi_rot[0]) # qw / q0
                            ]

                position = [ float(ndi_pos[0]/1000.0), # convert mm to m
                            float(ndi_pos[1]/1000.0),
                            float(ndi_pos[2]/1000.0)
                            ]

                positions.append(position)
                rotations.append(rotation)

                print(
                    f"Tool {tool.id} | "
                    f"position = "
                    f"({position[0]:+.3f}, "
                    f"{position[1]:+.3f}, "
                    f"{position[2]:+.3f}) mm | "
                    f"quaternion = "
                    f"({rotation[0]:+.6f}, "
                    f"{rotation[1]:+.6f}, "
                    f"{rotation[2]:+.6f}, "
                    f"{rotation[3]:+.6f})"
                )

            # Send all tracked tools from this frame to ROS 2
            if len(positions) > 0:
                send_to_ros(
                    self.ros_socket,
                    positions,
                    rotations
                )


# ------------------------------------------------------------
# NDI event handler
# ------------------------------------------------------------

class EventHandler:
    def __init__(self):
        self._name = "Event"

    def on_event(self, event):
        """Callback called whenever an NDI event occurs."""

        if event.is_error():
            print(f"ERROR: {str(event)}")
        else:
            print(f"{self._name}: {str(event)}")


# ------------------------------------------------------------
# Generic NDI system
# ------------------------------------------------------------

class NDUnknownSystem(NDCAPITracker):
    """Describes an unknown NDI Combined API system."""

    def _do_recording_start(self):
        pass

    def _do_recording_stop(self):
        pass

    def _do_start_streaming(self):
        pass

    def _do_stop_streaming(self):
        pass

    def _get_next_data_frame(self):
        pass


# ------------------------------------------------------------
# Main
# ------------------------------------------------------------

def main():

    # Uncomment for debugging
    # logging.basicConfig(
    #     level=logging.DEBUG,
    #     format="%(asctime)s : %(levelname)s : %(message)s"
    # )

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "connection",
        help="Connection (e.g. COM7 or P9-01234)"
    )

    parser.add_argument(
        "-l",
        "--load",
        nargs="*",
        help="Polaris wireless tool SROM filename (e.g. 8700339.rom)"
    )

    parser.add_argument(
        "-t",
        "--time",
        default=5,
        help="Length of time to track"
    )

    parser.add_argument(
        "-p",
        "--port",
        default=64432,
        type=int,
        help="Port for ROS 2 TCP receiver"
    )

    args = parser.parse_args()

    # --------------------------------------------------------
    # Connect to ROS 2 TCP receiver
    # --------------------------------------------------------

    ros_socket = socket.socket(
        socket.AF_INET,
        socket.SOCK_STREAM
    )

    try:
        ros_socket.connect(
            ("localhost", args.port)
        )

        print(
            f"Connected to ROS 2 receiver "
            f"on localhost:{args.port}"
        )

    except Exception as e:
        print(f"Could not connect to ROS 2 receiver: {e}")
        ros_socket.close()
        exit(-1)

    # --------------------------------------------------------
    # Determine NDI device type
    # --------------------------------------------------------

    ndiDevice = NDUnknownSystem()
    ndiDevice.set_connection(args.connection)

    if not ndiDevice.connect():
        print("Connection failed.")
        ros_socket.close()
        exit(-1)

    # Find out what this is using APIREV and VER
    api = ndiDevice.send_command("APIREV ", True)

    # Take off CRC and \r
    endIndex = len(api) - 5
    api = api[0:endIndex]

    print("API %s" % api)

    reply = ndiDevice.send_command("VER 4", True)

    # Take off CRC and \r
    endIndex = len(reply) - 5

    print(
        "Connected to %s" %
        reply[0:endIndex]
    )

    # First letter of API tells us product family
    isOptical = api[0] == "G"
    isEM = api[0] == "D"

    # Disconnect; will reconnect after determining device type
    ndiDevice.disconnect()

    # --------------------------------------------------------
    # Select correct NDI tracker
    # --------------------------------------------------------

    if isOptical:

        # G.003 = Vega/Lyra
        if api[2:5] == "003":
            ndiDevice = NDVega()
        else:
            # Spectra or Vicra
            ndiDevice = NDSpectra()

    elif isEM:

        ndiDevice = NDAurora()

    else:

        print("Unsupported device type.")
        ros_socket.close()
        exit(-1)

    # --------------------------------------------------------
    # Create handlers
    # --------------------------------------------------------

    data_handler = DataHandler(
        ros_socket
    )

    event_handler = EventHandler()

    # Register data listener
    ndiDevice.add_data_listener(
        data_handler.on_data_frame
    )

    # Register event listener
    ndiDevice.add_event_listener(
        event_handler.on_event
    )

    # --------------------------------------------------------
    # Connect to NDI system
    # --------------------------------------------------------

    print(
        "Connecting to %s %s" %
        (ndiDevice, args.connection)
    )

    ndiDevice.set_connection(
        args.connection
    )

    if not ndiDevice.connect():

        print("Connection failed.")
        ros_socket.close()
        exit(-1)

    # --------------------------------------------------------
    # Initialize
    # --------------------------------------------------------

    ndiDevice.initialize()

    # If Polaris and wireless tools were specified
    if (
        args.load is not None
        and len(args.load) > 0
        and isinstance(ndiDevice, NDPolaris)
    ):
        ndiDevice.add_wireless_tools(
            args.load
        )

    # --------------------------------------------------------
    # Start tracking
    # --------------------------------------------------------

    ndiDevice.start_tracking()

    sleep(0.25)

    # --------------------------------------------------------
    # Record tracking data
    # --------------------------------------------------------

    ndiDevice.start_recording()

    sleep(float(args.time))

    ndiDevice.stop_recording()

    # --------------------------------------------------------
    # Stop tracking
    # --------------------------------------------------------

    ndiDevice.stop_tracking()

    # --------------------------------------------------------
    # Disconnect
    # --------------------------------------------------------

    ndiDevice.disconnect()

    ros_socket.close()

    print("Disconnected from ROS 2 receiver")


if __name__ == "__main__":
    main()