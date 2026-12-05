import math
import argparse
import re
import sys
import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from rx200_dealer_interfaces.srv import GetClusterCoordinates, PickAndPlaceCard, PointToPosition, ValidatePickAndPlaceCard, GoHome, GetClusterTopRotation, DragCard, IsDealerReady
from rx200_dealer_client.rx200_dealer_client_node import PICK_AND_PLACE_SRV_NAME, POINT_TO_POSITION_SRV_NAME, VALIDATE_PICK_AND_PLACE_SRV_NAME, GO_HOME_SRV_NAME, DRAG_CARD_SRV_NAME, IS_DEALER_READY_SRV_NAME, TableCoordinates, ABOVE_TABLE_Z, ON_TABLE_Z
from rx200_dealer_client.rx200_vision_node import Colour, GET_CLUSTER_COORDINATES_SRV_NAME, GET_CLUSTER_TOP_ROTATION_SRV_NAME
import time
from typing import Optional

SRV_TIMEOUT_SECS = 10
OPTIMAL_CUBE_DISTANCE = 0.07
class ServicesClient:
    def __init__(self, node):
        self.node = node
        self.pick_and_place_client = node.create_client(PickAndPlaceCard, PICK_AND_PLACE_SRV_NAME)
        self._wait_for_service(self.pick_and_place_client)

        self.point_to_position_client = node.create_client(PointToPosition, POINT_TO_POSITION_SRV_NAME)
        self._wait_for_service(self.point_to_position_client)

        self.validate_pick_and_place_client = node.create_client(ValidatePickAndPlaceCard, VALIDATE_PICK_AND_PLACE_SRV_NAME)
        self._wait_for_service(self.validate_pick_and_place_client)

        self.drag_card_client = node.create_client(DragCard, DRAG_CARD_SRV_NAME)
        self._wait_for_service(self.drag_card_client)

        self.is_dealer_ready_client = node.create_client(IsDealerReady, IS_DEALER_READY_SRV_NAME)
        self._wait_for_service(self.is_dealer_ready_client)

        self.get_cluster_coordinates_client = node.create_client(
            GetClusterCoordinates,
            GET_CLUSTER_COORDINATES_SRV_NAME
        )
        self._wait_for_service(self.get_cluster_coordinates_client)

        self.go_home_client = node.create_client(
            GoHome,
            GO_HOME_SRV_NAME
        )
        self._wait_for_service(self.go_home_client)

        self.get_cluster_top_rotation_client = node.create_client(
            GetClusterTopRotation,
            GET_CLUSTER_TOP_ROTATION_SRV_NAME
        )
        self._wait_for_service(self.get_cluster_top_rotation_client)

    def _wait_for_service(self, client):
        discovery_timeout_sec = 3.0
        check_interval_sec = 0.2
        elapsed_sec = 0.0

        while elapsed_sec < discovery_timeout_sec:
            if client.wait_for_service(timeout_sec=check_interval_sec):
                return
            elapsed_sec += check_interval_sec

        if not client.wait_for_service(timeout_sec=0.0):
            raise RuntimeError(
                "MoveIt/dealer services were not discovered within "
                f"{discovery_timeout_sec:.0f} seconds. "
                "Launch MoveIt and the RX200 dealer node first, then run the CLI again."
            )

    def pick_and_place(self, start_coords: TableCoordinates, end_coords: TableCoordinates, start_roll_degrees: float = 0.0):
        request = PickAndPlaceCard.Request(start_x=start_coords.x, start_y=start_coords.y, end_x=end_coords.x, end_y=end_coords.y, start_roll_degrees=start_roll_degrees)
        future = self.pick_and_place_client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=SRV_TIMEOUT_SECS)

        if not future.done():
            raise RuntimeError(f'No response from {PICK_AND_PLACE_SRV_NAME} within {SRV_TIMEOUT_SECS}s')

        response = future.result()
        if response.accepted:
            print(f'Accepted: ({start_coords.x}, {start_coords.y}) -> ({end_coords.x}, {end_coords.y})')
        else:
            raise ValueError(f'Rejected: {response.error}')

    def block_until_dealer_ready(self):
        ready = False
        while not ready:
            future = self.is_dealer_ready_client.call_async(IsDealerReady.Request())
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=SRV_TIMEOUT_SECS)

            if not future.done():
                raise RuntimeError(f'No response from {IS_DEALER_READY_SRV_NAME} within {SRV_TIMEOUT_SECS}s')

            response = future.result()
            ready = response.ready
            print(".", end="")
            time.sleep(0.5)

    def drag_card(self, start_coords: TableCoordinates, end_coords: list[TableCoordinates]):
        end_x: list[float] = []
        end_y: list[float] = []
        for cur_end in end_coords:
            end_x.append(cur_end.x)
            end_y.append(cur_end.y)
        request = DragCard.Request(start_x=start_coords.x, start_y=start_coords.y, end_x=end_x, end_y=end_y, num_ends=len(end_coords))
        future = self.drag_card_client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=SRV_TIMEOUT_SECS)

        if not future.done():
            raise RuntimeError(f'No response from {DRAG_CARD_SRV_NAME} within {SRV_TIMEOUT_SECS}s')

        response = future.result()
        if response.accepted:
            print(f'Accepted: ({start_coords.x}, {start_coords.y}) -> ({end_coords})')
        else:
            raise ValueError(f'Rejected: {response.error}')

    def validate_pick_and_place(self, start_coords: TableCoordinates, end_coords: TableCoordinates):
        request = ValidatePickAndPlaceCard.Request(start_x=start_coords.x, start_y=start_coords.y, end_x=end_coords.x, end_y=end_coords.y)
        future = self.validate_pick_and_place_client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=SRV_TIMEOUT_SECS)

        if not future.done():
            raise RuntimeError(f'No response from {VALIDATE_PICK_AND_PLACE_SRV_NAME} within {SRV_TIMEOUT_SECS}s')

        response = future.result()
        if response.accepted:
            print(f'Validated: ({start_coords.x}, {start_coords.y}) -> ({end_coords.x}, {end_coords.y})')
        else:
            raise ValueError(f'Rejected: {response.error}')

    def point_to_position(self, coords: TableCoordinates, start_from_home: bool, reduce_z_factor: float):
        request = PointToPosition.Request(position_x=coords.x, position_y=coords.y, start_from_home=start_from_home, reduce_z_factor=reduce_z_factor)
        future = self.point_to_position_client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=SRV_TIMEOUT_SECS)

        if not future.done():
            raise RuntimeError(f'No response from {POINT_TO_POSITION_SRV_NAME} within {SRV_TIMEOUT_SECS}s')

        response = future.result()
        if response.accepted:
            print(f'Pointing to position ({coords.x}, {coords.y})')
        else:
            raise ValueError(f'Rejected: {response.error}')

    def go_home(self):
        request = GoHome.Request()
        future = self.go_home_client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=SRV_TIMEOUT_SECS)

        if not future.done():
            raise RuntimeError(f'No response from {POINT_TO_POSITION_SRV_NAME} within {SRV_TIMEOUT_SECS}s')

        response = future.result()
        if response.accepted:
            print(f'Going home')
        else:
            raise ValueError(f'Rejected: {response.error}')

    def _get_block_coordinates(self, colour: Colour) -> list[TableCoordinates]:
        future = self.get_cluster_coordinates_client.call_async(
            GetClusterCoordinates.Request(
                reference_frame = "rx200/base_link",
                colour_code = colour.value,
            )
        )
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=SRV_TIMEOUT_SECS)

        response = future.result()
        if not response.succeeded:
            raise RuntimeError(f"An error was raised when trying to get block coordinates: {response.error}")

        result: list[TableCoordinates] = []
        for i in range(response.num_clusters):
            result.append(TableCoordinates(response.x[i], response.y[i]))

        return result

    def get_block_top_rotation(self, colour: Colour) -> float:
        future = self.get_cluster_top_rotation_client.call_async(
            GetClusterTopRotation.Request(
                colour_code = colour.value,
            )
        )
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=SRV_TIMEOUT_SECS)

        response = future.result()
        if not response.succeeded:
            raise RuntimeError(f"An error was raised when trying to get block coordinates: {response.error}")

        return response.rotation_degrees


    def get_coords_and_tight_clusters(self, colour_to_pick: Colour) -> tuple[Optional[TableCoordinates], bool, list[tuple[Colour, float, TableCoordinates]]]:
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
            print(f"Couldn't find clusters for the colour {colour_to_pick} to figure out how close it is to other clusters")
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

def parse_coordinates(arg):
    position = arg.strip()
    x_y_str = position.split(',')
    if len(x_y_str) != 2:
        raise argparse.ArgumentTypeError(f"'{position}' is not a valid location. Use the format 'x,y' where x and y are floats")
    try:
        x = float(x_y_str[0].strip())
        y = float(x_y_str[1].strip())
    except ValueError:
        raise argparse.ArgumentTypeError(f"'{position}' is not a valid location. Use the format 'x,y' where x and y are floats")

    return TableCoordinates(x, y)

GRASP_OFFSET = 0.03

def push_out(coords: TableCoordinates, offset: float = GRASP_OFFSET) -> TableCoordinates:
    distance = math.hypot(coords.x, coords.y)
    scale = (distance + offset) / distance
    return TableCoordinates(coords.x * scale, coords.y * scale)


def make_coord_optimal(srv_client, colour: Colour) -> TableCoordinates:
    (coordinates, too_tight, other_clusters) = srv_client.get_coords_and_tight_clusters(colour)
    num_movements = 0;
    while too_tight and num_movements < 4:
        num_movements += 1
        ends: list[TableCoordinates] = [push_out(cur_other[2]) for cur_other in other_clusters if cur_other[1] < OPTIMAL_CUBE_DISTANCE]
        srv_client.drag_card(push_out(coordinates), ends)
        srv_client.block_until_dealer_ready()
        (coordinates, too_tight, other_clusters) = srv_client.get_coords_and_tight_clusters(colour)

    print("Coords now optimal")
    return coordinates


def deal(srv_client, start_coords: TableCoordinates, end_coords: TableCoordinates):
    colour = Colour.YELLOW
    coordinates = make_coord_optimal(srv_client, colour)

    try:
        answer = input(f"Press enter to proceed to {coordinates}: ")
    except EOFError:
        answer = 'c'
    except IndexError:
        answer = 'c'
    if answer.strip().lower() in ('c', 'cancel'):
        print("Deal cancelled")
        return

    z_reduce_factor = 0.0
    initial_coordinates = coordinates
    # srv_client.point_to_position(coordinates, True, z_reduce_factor)
    srv_client.point_to_position(coordinates, True, z_reduce_factor)
    # while z_reduce_factor < (ABOVE_TABLE_Z - ON_TABLE_Z):
    #     time.sleep(10)
    #     z_reduce_factor += 0.05
    #     srv_client.point_to_position(coordinates, False, z_reduce_factor)
    #     tmp_coords = srv_client.get_block_coordinates(colour)
    #     if len(tmp_coords) == 0:
    #         z_reduce_factor -= 0.05
    #         srv_client.point_to_position(coordinates, False, z_reduce_factor - z_reduce_factor)
    #         continue
    #     coordinates = tmp_coords
        # if abs(tmp_coords.x - initial_coordinates.x) < 0.01 and abs(tmp_coords.y - initial_coordinates.y) < 0.01:
        #     coordinates = tmp_coords
        # else:
        #     print(f"Coordinates {tmp_coords} seem to be quite far from {initial_coordinates}, not commiting to them")

    print("sleeping")
    srv_client.block_until_dealer_ready()
    rotation = srv_client.get_block_top_rotation(colour)
    # Remeasure frm abve
    # closer = srv_client.get_block_coordinates(colour)
    # if closer:
        # print(f"Refined position: {coordinates} -> {closer[0]}")
        # coordinates = closer '''
    end_coords = TableCoordinates(x=-0.1, y=0.2)
    srv_client.pick_and_place(push_out(coordinates), end_coords, rotation)

def build_parser():
    parser = argparse.ArgumentParser(prog='cli', description='Control the RX200 card dealer')
    subparsers = parser.add_subparsers(dest='command', required=True)

    deal_parser = subparsers.add_parser(
        'deal',
        help='Deal a card from one location to another',
        description='Points to the start location, waits for you to confirm the card is in the gripper, then moves it to the end location')
    deal_parser._negative_number_matcher = re.compile(r'^-\d*\.?\d+(,|$)')
    deal_parser.add_argument('start', type=parse_coordinates, metavar='START', help="pick up location as 'x,y'")
    deal_parser.add_argument('end', type=parse_coordinates, metavar='END', help="drop off location as 'x,y'")

    return parser

def main(args=None):
    # Parse before starting ROS so that bad input fails without waiting for services
    parsed = build_parser().parse_args(remove_ros_args(args if args is not None else sys.argv)[1:])

    rclpy.init(args=args)
    node = Node('rx200_dealer_cli')
    exit_code = 0
    try:
        srv_client = ServicesClient(node)
        # srv_client.go_home()
        if parsed.command == 'deal':
            deal(srv_client, parsed.start, parsed.end)
    except KeyboardInterrupt:
        print()
        exit_code = 130 # Exit code indicating SIGINT
    except (ValueError, RuntimeError) as ve:
        print(f"Error: {ve}", file=sys.stderr)
        exit_code = 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    sys.exit(exit_code)


if __name__ == '__main__':
    main()
