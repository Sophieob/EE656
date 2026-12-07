#!/usr/bin/env python3
from rx200_dealer_interfaces.srv import (
    GetClusterCoordinates,
    GetClusterTopRotation,
    PickAndPlaceCard,
    GoHome,
    DragCard,
    IsDealerReady,
)
import json
import math
import threading
import time
from typing import Optional
import tkinter as tk
from tkinter import messagebox
 
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Image as ROSImage
from cv_bridge import CvBridge
from PIL import Image, ImageTk

from rx200_dealer_client.cli import push_out, GRASP_OFFSET
from rx200_dealer_client.rx200_dealer_client_node import TableCoordinates
from rx200_dealer_client.rx200_dealer_client_node import PICK_AND_PLACE_SRV_NAME, POINT_TO_POSITION_SRV_NAME, VALIDATE_PICK_AND_PLACE_SRV_NAME, GO_HOME_SRV_NAME, DRAG_CARD_SRV_NAME, IS_DEALER_READY_SRV_NAME, TableCoordinates, ABOVE_TABLE_Z, ON_TABLE_Z
from rx200_dealer_client.rx200_vision_node import Colour, GET_CLUSTER_COORDINATES_SRV_NAME, GET_CLUSTER_TOP_ROTATION_SRV_NAME
 
COLORS = {
"red": ("RED", "#e53935"),
"blue": ("BLUE", "#1e88e5"),
"yellow": ("YELLOW", "#fdd835"),
}
SRV_TIMEOUT_SECS = 10
OPTIMAL_CUBE_DISTANCE = 0.065

class StackingGuiNode(Node):
    def __init__(self):
        super().__init__("stacking_gui")

        # Metres to push each pick point away from the robot base (same default as cli.py)
        self.declare_parameter("grasp_offset", GRASP_OFFSET)

        # Retry logic: after each pick, look again from the home position and if the specified cube is still on the table, try again
        self.declare_parameter("max_attempts", 3)
        self.declare_parameter("stack_exclusion_radius", 0.06)
        self.declare_parameter("verify_settle_secs", 1.5)

        # Existing stacking-order publisher
        self.publisher = self.create_publisher(
            String, "/ee656/stacking_order", 10
        )

        # Request block positions from the existing vision node.
        self.cluster_client = self.create_client(
            GetClusterCoordinates,
            GET_CLUSTER_COORDINATES_SRV_NAME
        )

        # Vision service: top-face rotation of a cube, so the gripper can line up with it
        self.rotation_client = self.create_client(
            GetClusterTopRotation, GET_CLUSTER_TOP_ROTATION_SRV_NAME,
        )

        # Dealer service: request one pick-and-place operation.
        self.pick_client = self.create_client(
            PickAndPlaceCard,
            PICK_AND_PLACE_SRV_NAME,
        )

        # Existing dealer service for returning the robot home.
        self.home_client = self.create_client(
            GoHome,
            GO_HOME_SRV_NAME,
        )
        self.drag_card_client = self.create_client(DragCard, DRAG_CARD_SRV_NAME)

        self.is_dealer_ready_client = self.create_client(IsDealerReady, IS_DEALER_READY_SRV_NAME)

        # Receive dealer movement status.
        self.status_events = []
        self.status_subscription = self.create_subscription(
            String,
            "/rx200_dealer/status",
            self.dealer_status_callback,
            10,
        )
 
        # Camera image handling
        self.bridge = CvBridge()
        self.latest_image = None
        self.image_lock = threading.Lock()
 
        self.camera_subscription = self.create_subscription(
            ROSImage,
            "/camera/camera/color/image_raw",
            self.camera_callback,
            1
        )

    def _call_service(self, client, request, srv_name: str):
        # main() already spins this node in a background thread, so wait for the
        # future here instead of calling spin_until_future_complete (which would
        # try to spin the node a second time). Must not be called from the Tk thread.
        future = client.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout=SRV_TIMEOUT_SECS):
            raise RuntimeError(f'No response from {srv_name} within {SRV_TIMEOUT_SECS}s')
        return future.result()

    def block_until_dealer_ready(self, poll_period_secs: float = 0.2):
        while not self._call_service(self.is_dealer_ready_client, IsDealerReady.Request(), IS_DEALER_READY_SRV_NAME).ready:
            time.sleep(poll_period_secs)

    def drag_card(self, start_coords: TableCoordinates, end_coords: list[TableCoordinates]):
        end_x: list[float] = []
        end_y: list[float] = []
        for cur_end in end_coords:
            end_x.append(cur_end.x)
            end_y.append(cur_end.y)
        request = DragCard.Request(start_x=start_coords.x, start_y=start_coords.y, end_x=end_x, end_y=end_y, num_ends=len(end_coords))
        response = self._call_service(self.drag_card_client, request, DRAG_CARD_SRV_NAME)
        if response.accepted:
            self.get_logger().info(f'Drag accepted: ({start_coords.x:.3f}, {start_coords.y:.3f}) -> {end_coords}')
        else:
            raise ValueError(f'Rejected: {response.error}')

    def _get_block_coordinates(self, colour: Colour) -> list[TableCoordinates]:
        request = GetClusterCoordinates.Request(
            reference_frame="rx200/base_link",
            colour_code=colour.value,
        )
        response = self._call_service(self.cluster_client, request, GET_CLUSTER_COORDINATES_SRV_NAME)
        if not response.succeeded:
            raise RuntimeError(f"An error was raised when trying to get block coordinates: {response.error}")

        return [TableCoordinates(response.x[i], response.y[i]) for i in range(response.num_clusters)]

    def get_coords_and_close_clusters(self, colour_to_pick: Colour) -> tuple[Optional[TableCoordinates], bool, list[tuple[Colour, float, TableCoordinates]]]:
        clusters: list[tuple[Colour, TableCoordinates]] = []
        ref_coords = None
        distances: list[tuple[Colour, float, TableCoordinates]] = []
        too_tight: bool = False
        for cur_colour in Colour:
            if cur_colour == Colour.UNKNOWN:
                continue

            cur_clusters = self._get_block_coordinates(cur_colour)
            if cur_clusters is not None and len(cur_clusters) > 0:
                clusters.append((cur_colour, cur_clusters[0]))
                if cur_colour == colour_to_pick:
                    ref_coords = cur_clusters[0]

        if ref_coords is None:
            return (ref_coords, too_tight, distances)

        # Get distances from all clusters to find out which ones are too close
        for cur_colour, cur_coords in clusters:
            if cur_colour == colour_to_pick:
                continue

            distance = ref_coords.get_distance(cur_coords)
            if distance < OPTIMAL_CUBE_DISTANCE:
                too_tight = True
            distances.append((cur_colour, distance, cur_coords))

        return (ref_coords, too_tight, distances)

    def make_coord_optimal(self, colour: Colour) -> TableCoordinates:
        (coordinates, too_tight, other_clusters) = self.get_coords_and_close_clusters(colour)
        num_movements = 0
        while too_tight and num_movements <= 3:
            num_movements += 1
            ends: list[TableCoordinates] = [push_out(cur_other[2]) for cur_other in other_clusters if cur_other[1] < OPTIMAL_CUBE_DISTANCE]
            self.drag_card(push_out(coordinates), ends)
            self.block_until_dealer_ready()
            (coordinates, too_tight, other_clusters) = self.get_coords_and_close_clusters(colour)

        if coordinates is None:
            raise RuntimeError(f"Vision could not find the {colour.name} block")

        self.get_logger().info(f"{colour.name}: coordinates now optimal after {num_movements} drag(s)")
        return coordinates
 
    def camera_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding="rgb8"
            )
 
            with self.image_lock:
                self.latest_image = frame
 
        except Exception as e:
            self.get_logger().warning(
                f"Could not process camera image: {e}"
            )
 
    def send_order(self, order):
        msg = String()
        msg.data = json.dumps({"order_bottom_to_top": order})
        self.publisher.publish(msg)
        self.get_logger().info(
            "Published order bottom to top: " + " -> ".join(order)
        )   

    def dealer_status_callback(self, msg):
        """Keep status events so short BUSY transitions are not missed."""
        self.status_events.append(msg.data)

        # Keep the event history bounded.
        if len(self.status_events) > 1000:
            del self.status_events[:-500]
 
class App:
    def __init__(self, node):
        self.node = node
        self.order = []
        self.camera_photo = None
 
        self.root = tk.Tk()
        self.root.title("EE656 Assignment 2 - Cube Stacking")
        self.root.geometry("1100x700")
        self.root.minsize(950, 620)
        self.root.configure(bg="#f4f6f8")
        self.root.protocol("WM_DELETE_WINDOW", self.close)
 
        # Main heading
        tk.Label(
            self.root,
            text="CUBE STACKING PLANNER",
            font=("Arial", 20, "bold"),
            bg="#f4f6f8",
            fg="#17202a"
        ).pack(pady=(16, 4))
 
        tk.Label(
            self.root,
            text="Choose the order from BOTTOM to TOP",
            font=("Arial", 12),
            bg="#f4f6f8",
            fg="#455a64"
        ).pack(pady=(0, 12))
 
        # Main content: camera on the left, controls on the right
        content = tk.Frame(self.root, bg="#f4f6f8")
        content.pack(fill="both", expand=True, padx=18, pady=8)
 
        # --------------------------------------------------
        # LEFT PANEL: LIVE CAMERA
        # --------------------------------------------------
        camera_frame = tk.Frame(
            content,
            bg="#e8edf1",
            bd=1,
            relief="solid"
        )
        camera_frame.pack(
            side="left",
            fill="both",
            expand=True,
            padx=(0, 12)
        )
 
        tk.Label(
            camera_frame,
            text="LIVE ROBOT CAMERA",
            font=("Arial", 14, "bold"),
            bg="#e8edf1",
            fg="#17202a"
        ).pack(pady=(14, 8))
 
        self.camera_label = tk.Label(
            camera_frame,
            text="Waiting for camera images...",
            font=("Arial", 11),
            bg="#202830",
            fg="white",
            width=50,
            height=18
        )
        self.camera_label.pack(
            fill="both",
            expand=True,
            padx=12,
            pady=(0, 8)
        )
 
        self.camera_status = tk.Label(
            camera_frame,
            text="Camera: waiting for stream",
            font=("Arial", 10),
            bg="#e8edf1",
            fg="#455a64"
        )
        self.camera_status.pack(pady=(0, 12))
 
        # --------------------------------------------------
        # RIGHT PANEL: EXISTING STACKING CONTROLS
        # --------------------------------------------------
        controls = tk.Frame(content, bg="#f4f6f8", width=420)
        controls.pack(side="right", fill="y", padx=(8, 0))
        controls.pack_propagate(False)
 
        self.prompt = tk.Label(
            controls,
            text="",
            font=("Arial", 13, "bold"),
            bg="#f4f6f8",
            fg="#263238",
            wraplength=380
        )
        self.prompt.pack(pady=(12, 8))
 
        row = tk.Frame(controls, bg="#f4f6f8")
        row.pack(pady=8)
 
        self.buttons = {}
 
        for i, color in enumerate(("red", "blue", "yellow")):
            label, hexcolor = COLORS[color]
 
            button = tk.Button(
                row,
                text=label,
                width=9,
                height=3,
                font=("Arial", 10, "bold"),
                bg=hexcolor,
                activebackground=hexcolor,
                command=lambda c=color: self.choose(c),
                bd=3
            )
            button.grid(row=0, column=i, padx=4)
            self.buttons[color] = button
 
        tk.Label(
            controls,
            text="Planned stack (bottom → top)",
            font=("Arial", 12, "bold"),
            bg="#f4f6f8",
            fg="#263238"
        ).pack(pady=(18, 8))
 
        frame = tk.Frame(
            controls,
            bg="#e8edf1",
            bd=1,
            relief="solid"
        )
        frame.pack(fill="x", padx=8)
 
        self.slots = []
 
        for name in ("BOTTOM", "MIDDLE", "TOP"):
            slot_row = tk.Frame(frame, bg="#e8edf1")
            slot_row.pack(fill="x", padx=8, pady=6)
 
            tk.Label(
                slot_row,
                text=name,
                width=8,
                anchor="w",
                font=("Arial", 9, "bold"),
                bg="#e8edf1",
                fg="#455a64"
            ).pack(side="left")
 
            slot = tk.Label(
                slot_row,
                text="- choose a colour -",
                width=17,
                height=2,
                font=("Arial", 10, "bold"),
                bg="white",
                fg="#607d8b",
                relief="groove"
            )
            slot.pack(side="left", padx=5)
            self.slots.append(slot)
 
        self.status = tk.Label(
            controls,
            text="",
            font=("Arial", 10),
            bg="#f4f6f8",
            fg="#455a64",
            wraplength=380
        )
        self.status.pack(pady=12)

        # Detect blocks button
        self.detect_btn = tk.Button(
            controls,
            text="DETECT BLOCKS",
            width=20,
            command=self.detect_blocks
        )
        self.detect_btn.pack(pady=5)

        # Display detected block positions
        self.detection_output = tk.Label(
            controls,
            text="No blocks detected yet.",
            font=("Arial", 10),
            bg="#f4f6f8",
            fg="#263238",
            justify="left",
            anchor="w",
            wraplength=380
        )
        self.detection_output.pack(fill="x", padx=8, pady=5)
    
        actions = tk.Frame(controls, bg="#f4f6f8")
        actions.pack(pady=5)
 
        tk.Button(
            actions,
            text="UNDO LAST",
            width=11,
            command=self.undo
        ).grid(row=0, column=0, padx=3, pady=3)
 
        tk.Button(
            actions,
            text="RESET",
            width=9,
            command=self.reset
        ).grid(row=0, column=1, padx=3, pady=3)
 
        self.confirm_btn = tk.Button(
            actions,
            text="CONFIRM ORDER",
            width=14,
            state="disabled",
            bg="#2e7d32",
            fg="white",
            font=("Arial", 9, "bold"),
            command=self.confirm
        )
        self.confirm_btn.grid(row=1, column=0, columnspan=2, pady=6)

        # Manually return the robot to its configured home pose.
        self.home_btn = tk.Button(
            actions,
            text="HOME",
            width=14,
            bg="#1565c0",
            fg="white",
            font=("Arial", 9, "bold"),
            command=self.go_home,
        )
        self.home_btn.grid(row=2, column=0, columnspan=2, pady=6)
 
        self.detected_blocks = {
            "RED": [],
            "BLUE": [],
            "YELLOW": [],
        }
        
        self.refresh()
 
        # Refresh camera display through Tkinter's event loop
        self.update_camera()
 
    # --------------------------------------------------
    # CAMERA DISPLAY
    # --------------------------------------------------
    def update_camera(self):
        try:
            with self.node.image_lock:
                frame = self.node.latest_image
 
            if frame is not None:
                image = Image.fromarray(frame)
 
                # Keep the image inside the camera panel
                image.thumbnail((620, 440), Image.LANCZOS)
 
                self.camera_photo = ImageTk.PhotoImage(image)
 
                self.camera_label.configure(
                    image=self.camera_photo,
                    text=""
                )
 
                self.camera_status.configure(
                    text=f"Camera: receiving images ({image.width} × {image.height})"
                )
 
        except Exception as e:
            self.node.get_logger().warning(
                f"Camera display error: {e}"
            )
 
        finally:
            if self.root.winfo_exists():
                self.root.after(100, self.update_camera)
 
    # --------------------------------------------------
    # EXISTING STACKING LOGIC
    # --------------------------------------------------
    
    def detect_blocks(self):
        """Request the positions of the three block colours."""

        if not self.node.cluster_client.service_is_ready():
            self.status.config(
                text="Vision service is unavailable. "
                    "Start the RX200 vision node first."
            )
            return

        self.detected_blocks = {}
        self.detection_colours = [
            ("RED", 1),
            ("BLUE", 3),
            ("YELLOW", 2),
        ]
        self.detection_index = 0

        self.detect_btn.config(state="disabled")
        self.detection_output.config(text="Detecting blocks...")
        self.status.config(text="Requesting block coordinates...")

        self.request_next_colour()


    def request_next_colour(self):
        """Request coordinates for the next colour."""

        if self.detection_index >= len(self.detection_colours):
            self.show_detection_results()
            return

        colour_name, colour_code = (
            self.detection_colours[self.detection_index]
        )

        request = GetClusterCoordinates.Request()
        request.reference_frame = "rx200/base_link"
        request.colour_code = colour_code

        self.current_detection_colour = colour_name

        self.detection_future = (
            self.node.cluster_client.call_async(request)
        )

        # Poll the service result without blocking the GUI.
        self.root.after(100, self.check_detection_result)


    def check_detection_result(self):
        """Check whether the current service request has finished."""

        if not self.detection_future.done():
            self.root.after(100, self.check_detection_result)
            return

        colour_name = self.current_detection_colour

        try:
            response = self.detection_future.result()

            if response is None:
                raise RuntimeError("The vision service returned no response.")

            if not response.succeeded:
                raise RuntimeError(response.error)

            positions = []

            for x, y, z in zip(
                response.x,
                response.y,
                response.z
            ):
                positions.append((x, y, z))

            self.detected_blocks[colour_name] = positions

        except Exception as error:
            self.detected_blocks[colour_name] = None

            self.node.get_logger().error(
                f"Detection failed for {colour_name}: {error}"
            )

        self.detection_index += 1
        self.request_next_colour()


    def show_detection_results(self):
        """Display the coordinates returned by the vision service."""

        lines = ["BLOCK DETECTION RESULTS", ""]

        for colour_name, _ in self.detection_colours:
            positions = self.detected_blocks.get(colour_name)

            if positions is None:
                lines.append(f"{colour_name}: Request failed")

            elif not positions:
                lines.append(f"{colour_name}: Not detected")

            else:
                lines.append(f"{colour_name}: {len(positions)} detected")

                for index, (x, y, z) in enumerate(positions, start=1):
                    lines.append(
                        f"  Block {index}: "
                        f"X={x:.3f}, Y={y:.3f}, Z={z:.3f} m"
                    )

            lines.append("")

        self.detection_output.config(text="\n".join(lines))
        self.detect_btn.config(state="normal")
        self.status.config(text="Block detection completed.")
    
    def choose(self, c):
        if c not in self.order and len(self.order) < 3:
            self.order.append(c)
            self.refresh()
 
    def undo(self):
        if self.order:
            self.order.pop()
            self.refresh()
 
    def reset(self):
        self.order = []
        self.refresh()
 
    def refresh(self):
        """Refresh the order display without starting robot movement."""

        names = ("bottom", "middle", "top")

        for i, slot in enumerate(self.slots):
            if i < len(self.order):
                c = self.order[i]
                slot.config(
                    text=COLORS[c][0],
                    bg=COLORS[c][1],
                    fg="#212121",
                )
            else:
                slot.config(
                    text="- choose a colour -",
                    bg="white",
                    fg="#607d8b",
                )

        for c, button in self.buttons.items():
            button.config(
                state="disabled" if c in self.order else "normal"
            )

        if len(self.order) < 3:
            self.prompt.config(
                text=f"Select the {names[len(self.order)]} cube "
                     f"({len(self.order) + 1} of 3)"
            )
            self.status.config(
                text=f"{3 - len(self.order)} cube(s) left to choose."
            )
            self.confirm_btn.config(state="disabled")
        else:
            self.prompt.config(text="Your stacking order is ready")
            self.status.config(
                text="Order: " + " → ".join(
                    c.upper() for c in self.order
                )
            )
            self.confirm_btn.config(state="normal")

    def start_stacking(self):
        """Validate detections and start the bottom-to-top sequence."""

        if len(self.order) != 3 or set(self.order) != {
            "blue", "yellow", "red"
        }:
            messagebox.showerror(
                "Invalid order",
                "Select each of the three colours exactly once.",
            )
            return

        if not self.node.pick_client.service_is_ready():
            messagebox.showerror(
                "Dealer unavailable",
                "The pick-and-place service is not available.",
            )
            return

        if not self.node.cluster_client.service_is_ready():
            messagebox.showerror(
                "Vision unavailable",
                "The block-coordinate service is not available.",
            )
            return

        for colour in ("BLUE", "YELLOW", "RED"):
            positions = self.detected_blocks.get(colour)

            if positions is None or len(positions) != 1:
                messagebox.showerror(
                    "Detection required",
                    f"Expected exactly one {colour} block.\n"
                    "Run block detection again and verify the results.",
                )
                return

        self.stack_destination = (-0.1, 0.2)
        self.stack_sequence = list(self.order)
        self.stack_index = 0

        # Retry tracking
        self.stack_attempts = 1
        self.attempt_counts = {}
        self.last_positions = {c: self.detected_blocks[c][0] for c in ("BLUE", "YELLOW", "RED")}

        self.confirm_btn.config(state="disabled")
        self.detect_btn.config(state="disabled")
        self.home_btn.config(state="disabled")
        self.status.config(text="Starting stacking sequence...")

        self.run_next_stack_step()

    def run_next_stack_step(self):
        """Submit one block movement at a time."""

        if self.stack_index >= len(self.stack_sequence):
            self.status.config(text="Stacking sequence completed.")

            messagebox.showinfo(
                "Stacking completed",
                "The dealer reported completion for every block.",
            )

            self.confirm_btn.config(state="normal")
            self.detect_btn.config(state="normal")
            self.home_btn.config(state="normal")
            return

        colour = self.stack_sequence[self.stack_index]
        max_attempts = int(self.node.get_parameter("max_attempts").value)
        self.status.config(
            text=f"{colour.upper()}: attempt {self.stack_attempts}/{max_attempts} - "
            "separating from nearby cubes..."
        )

        self.optimise_result = {}

        def optimise():
            try:
                self.optimise_result["coords"] = self.node.make_coord_optimal(Colour[colour.upper()])
            except Exception as error:
                self.optimise_result["error"] = error

        self.optimise_thread = threading.Thread(target=optimise, daemon=True)
        self.optimise_thread.start()
        self.root.after(100, self.check_optimise_result)

    def check_optimise_result(self):
        # Wait for make_coord_optimal, then measure the rotation and pick
        if self.optimise_thread.is_alive():
            self.root.after(100, self.check_optimise_result)
            return

        if "error" in self.optimise_result:
            self.stop_stacking(f"Could not get clear coordinates: {self.optimise_result['error']}")
            return

        colour = self.stack_sequence[self.stack_index]
        coords = self.optimise_result["coords"]
        self.last_positions[colour.upper()] = (coords.x, coords.y, 0.0)

        # Apply the same grasp offset as cli.py so that the gripper reaches the centre of the cube
        offset = float(self.node.get_parameter("grasp_offset").value)
        target = push_out(coords, offset)
        self.node.get_logger().info(
            f"{colour.upper()}: detected ({coords.x:.3f}, {coords.y:.3f}) -> grasping at "
            f"({target.x:.3f}, {target.y:.3f}) with offset {offset * 100:.1f} cm"
        )

        self.stack_target = target
        self.status.config(text=f"Measuring {colour.upper()} cube rotation...")

        # As vision for the cube's rotation before picking it
        colour_codes = {"RED": 1, "YELLOW": 2, "BLUE": 3}
        if not self.node.rotation_client.service_is_ready():
            self.node.get_logger().warning("Rotation service unavailable; picking with roll 0")
            self.send_pick_request(0.0)
            return
        rotation_request = GetClusterTopRotation.Request()
        rotation_request.colour_code = colour_codes[colour.upper()]
        self.rotation_future = self.node.rotation_client.call_async(rotation_request)
        self.root.after(100, self.check_rotation_result)
    
    def check_rotation_result(self):
        # Wait for the rotation then send the pick request with it
        if not self.rotation_future.done():
            self.root.after(100, self.check_rotation_result)
            return

        colour = self.stack_sequence[self.stack_index]
        roll = 0.0
        try:
            response = self.rotation_future.result()
            if response is None or not response.succeeded:
                raise RuntimeError(response.error if response else "no response")
            roll = float(response.rotation_degrees)
            self.node.get_logger().info(f"{colour.upper()}: rotating gripper by {roll:.1f} deg")
        except Exception as error:
            # Still try to pick 
            self.node.get_logger().warning(
                f"Could not measure {colour.upper()} rotation ({error}); picking with roll 0"
            )

        self.send_pick_request(roll)
    
    def send_pick_request(self, roll_degrees):
        #Send the pick and place request for th current cube
        
        colour = self.stack_sequence[self.stack_index]
        target = self.stack_target

        # The dealer service accepts X and Y, not Z.
        request = PickAndPlaceCard.Request()
        request.start_x = float(target.x)
        request.start_y = float(target.y)
        request.start_roll_degrees = float(roll_degrees)
        request.end_x = float(self.stack_destination[0])
        request.end_y = float(self.stack_destination[1])
        request.level = self.stack_index

        # Capture the event index before submitting the request.
        self.stack_status_event_index = len(self.node.status_events)
        self.stack_saw_busy = False
        self.stack_request_accepted = False

        self.status.config(
            text=f"Requesting {colour.upper()} block "
                 f"(stack level {self.stack_index})..."
        )

        self.stack_future = self.node.pick_client.call_async(request)

        self.root.after(100, self.check_stack_service_result)

    def check_stack_service_result(self):
        """Wait for the dealer to accept the request."""

        if not self.stack_future.done():
            self.root.after(100, self.check_stack_service_result)
            return

        try:
            response = self.stack_future.result()

            if response is None:
                raise RuntimeError("The dealer returned no response.")

            if not response.accepted:
                raise RuntimeError(
                    response.error or "The dealer rejected the request."
                )

        except Exception as error:
            self.stop_stacking(str(error))
            return

        self.stack_request_accepted = True

        colour = self.stack_sequence[self.stack_index]

        self.status.config(
            text=f"{colour.upper()} movement accepted; waiting for robot..."
        )

        self.root.after(100, self.check_stack_status)

    def check_stack_status(self):
        """Wait for BUSY followed by COMPLETED, or stop on FAULT."""

        events = self.node.status_events[
            self.stack_status_event_index:
        ]

        for event in events:
            status = event.split(":", 1)[0].strip().upper()

            if status == "FAULT":
                self.stop_stacking(event)
                return

            if status == "BUSY":
                self.stack_saw_busy = True

            elif status == "COMPLETED" and self.stack_saw_busy:
                colour = self.stack_sequence[self.stack_index]

                self.status.config(
                    text=f"{colour.upper()} sequence finished - checking the cube was picked up"
                )

                # self.stack_index += 1

                # Give the GUI a moment to update before the next request.
                # self.root.after(500, self.run_next_stack_step)
                settle_ms = int(1000 * float(self.node.get_parameter("verify_settle_secs").value))
                self.root.after(settle_ms, lambda: self.detect_colour(colour, self.check_pick_result))
                return

        self.root.after(100, self.check_stack_status)
    
    def check_pick_result(self, positions):
        # After a pick, if the cube is gone from the table = success, still there = try again up to max_attempts
        colour = self.stack_sequence[self.stack_index]
        max_attempts = int(self.node.get_parameter("max_attempts").value)

        if positions is None:
            self.stop_stacking(f"Vision request failed while checking the {colour.upper()} pick")
            return
        
        remaining = self.off_stack(positions)

        if not remaining:
            # Sucess, only now move up a stack level
            self.attempt_counts[colour.upper()] = self.stack_attempts
            self.node.get_logger().info(
                f"{colour.upper()}: picked and places near {self.stack_attempts} attempt(s))")
            self.status.config(
                text=f"{colour.upper()} placed successfully "
                f"(attempt {self.stack_attempts}/{max_attempts})"
            )
            self.stack_index += 1
            self.stack_attempts = 1
            if self.stack_index >= len(self.stack_sequence):
                summary = ", ".join(f"{c}: {n}" for c, n in self.attempt_counts.items())
                self.node.get_logger().info(f"Attempts per cube - {summary}")
            self.root.after(500, self.run_next_stack_step)
            return

        x, y, _ = remaining[0]
        self.node.get_logger().warning(
            f"{colour.upper()}: still on the table at ({x:.3f}, {y:.3f}) after attempt "
            f"{self.stack_attempts}/{max_attempts}")
        
        if self.stack_attempts >= max_attempts:
            self.stop_stacking(
                f"{colour.upper()} not picked up - retrying"
                f"Check that it is upright, reachable and not touching another cube"
            )
            return

        # Try the same cube again at a different stack level
        self.stack_attempts += 1
        self.status.config(
            text=f"{colour.upper()} not picked up - retrying "
            f"(attempt {self.stack_attempts}/{max_attempts})..."
        )
        self.root.after(500, self.run_next_stack_step)

    def detect_colour(self, colour, on_done):
        # ASk vision node for one colour without blocking the GUI
        colour_codes = {"RED":1, "YELLOW": 2, "BLUE": 3}

        if not self.node.cluster_client.service_is_ready():
            on_done(None)
            return
        
        request =GetClusterCoordinates.Request()
        request.reference_frame = "rx200/base_link"
        request.colour_code = colour_codes[colour.upper()]
        future = self.node.cluster_client.call_async(request)

        def check():
            if not future.done():
                self.root.after(100, check)
                return
            try:
                response = future.result()
                if response is None or not response.succeeded:
                    raise RuntimeError(response.error if response else "no response")
                on_done([(x, y, z) for x, y, z in zip (response.x, response.y, response.z)])
            except Exception as error:
                self.node.get_logger().error(f"Detection failed for {colour.upper()}: {error}")
                on_done(None)
            
        self.root.after(100, check)

    def off_stack(self, positions):
        # Drop detections at the stack position, so the cube placed isn't counted as being still on the table

        sx, sy = self.stack_destination
        radius = float(self.node.get_parameter("stack_exclusion_radius").value)
        return [p for p in positions if math.hypot(p[0] - sx, p[1] - sy) > radius]

    def stop_stacking(self, reason):
        """Stop the GUI sequence without submitting further movements."""

        self.status.config(text="Stacking stopped. Check the robot.")

        self.confirm_btn.config(state="disabled")
        self.detect_btn.config(state="normal")
        self.home_btn.config(state="normal")

        messagebox.showerror(
            "Stacking stopped",
            f"No further blocks will be submitted.\n\n{reason}\n\n"
            "Inspect the physical robot and dealer status before "
            "attempting another run.",
        )
    
    def go_home(self):
        """Request the existing dealer home service without blocking Tkinter."""

        if not self.node.home_client.service_is_ready():
            messagebox.showerror(
                "Home service unavailable",
                "The /go_home service is not available. "
                "Check that the dealer node is running.",
            )
            return

        self.home_btn.config(state="disabled")
        self.status.config(text="Requesting robot home position...")

        try:
            future = self.node.home_client.call_async(
                GoHome.Request()
            )
        except Exception as error:
            self.home_btn.config(state="normal")
            messagebox.showerror("Home request failed", str(error))
            return

        def check_home_result():
            if not future.done():
                self.root.after(100, check_home_result)
                return

            self.home_btn.config(state="normal")

            try:
                response = future.result()
                if response is None:
                    raise RuntimeError("The dealer returned no response.")

                if not response.accepted:
                    raise RuntimeError(
                        response.error or "The dealer rejected the request."
                    )

                self.status.config(
                    text="Home request accepted. Waiting for the robot..."
                )

            except Exception as error:
                self.status.config(text="Home request failed.")
                messagebox.showerror("Home request failed", str(error))

        self.root.after(100, check_home_result)

    def confirm(self):
        if len(self.order) != 3:
            messagebox.showwarning(
                "Incomplete order",
                "Select all three colours first.",
            )
            return

        if not messagebox.askyesno(
            "Confirm physical movement",
            "The RX200 will move and pick up the detected blocks.\n\n"
            "Stacking order, bottom to top:\n"
            + " → ".join(c.upper() for c in self.order)
            + "\n\n"
            "Confirm that the workspace is clear, the blocks are "
            "reachable, and the emergency stop is accessible.\n\n"
            "Start robot movement?",
        ):
            return

        self.node.send_order(self.order.copy())
        self.start_stacking()
 
    def close(self):
        self.root.destroy()
 
def main(args=None):
    rclpy.init(args=args)
    node=StackingGuiNode()
    thread=threading.Thread(target=rclpy.spin,args=(node,),daemon=True); thread.start()
    app=App(node)
    try: app.root.mainloop()
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
 
if __name__=="__main__": main()
 
 
