import rclpy
import numpy # TODO: Not sure if allowed
from rclpy.node import Node
from enum import Enum
from dataclasses import dataclass
from std_srvs.srv import SetBool
from interbotix_perception_msgs.srv import ClusterInfoArray, FilterParams
from interbotix_perception_msgs.msg import ClusterInfo
from colorsys import rgb_to_hsv
import tf2_ros
from tf_transformations import euler_from_quaternion
from rclpy.time import Time
from rclpy.duration import Duration
from interbotix_common_modules import angle_manipulation
from rx200_dealer_interfaces.srv import GetClusterCoordinates
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

GET_CLUSTER_COORDINATES_SRV_NAME: str = "get_cluster_coordinates"

class Colour(Enum):
    UNKNOWN = 0
    RED = 1
    YELLOW = 2
    BLUE = 3

@dataclass
class Position:
    x: float
    y: float
    z: float

class RX200VisionNode(Node):
    def __init__(self):
        super().__init__('rx200_vision')
        self.create_service(GetClusterCoordinates, GET_CLUSTER_COORDINATES_SRV_NAME, self.handle_get_cluster_coordinates)

        self.set_params_client = self.create_client(
            FilterParams,
            f'/pc_filter/set_filter_params',
            callback_group=ReentrantCallbackGroup(),
        )
        self._wait_for_service(self.set_params_client)
        self.get_cluster_positions_client = self.create_client(
            ClusterInfoArray,
            f'/pc_filter/get_cluster_positions',
            callback_group=ReentrantCallbackGroup(),
        )
        self._wait_for_service(self.get_cluster_positions_client)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    async def _set_filter_params(self):
        # Based on the params we set in class
        params = FilterParams.Request()
        params.cluster_max_size = 1000
        params.cluster_min_size = 50
        params.cluster_tol = 0.02
        params.plane_dist_thresh = 0.005
        params.plane_max_iter = 100
        params.ror_min_neighbors = 8
        params.ror_radius_search = 0.01
        params.voxel_leaf_size = 0.004
        params.x_filter_max = 0.5
        params.x_filter_min = -0.5
        params.y_filter_max = 0.5
        params.y_filter_min = -0.5
        params.z_filter_max = 0.56
        params.z_filter_min = 0.2

        await self.set_params_client.call_async(params)

    async def handle_get_cluster_coordinates(self, request, response):
        try:
            colour = Colour(request.colour_code)
            clusters = await self._get_clusters(request.reference_frame, colour)
            response.num_clusters = len(clusters)
            for i in range(len(clusters)):
                response.x.append(clusters[i].x)
                response.y.append(clusters[i].y)
                response.z.append(clusters[i].z)
        except Exception as e:
            response.succeeded = False
            response.error = str(e)
            return response

        response.succeeded = True
        return response

    async def _get_clusters(self, reference_frame: str, colour: Colour) -> list[Position]:
        self.get_logger().info(f"get clusters called for colour {colour}")

        # await self._set_filter_params() # TODO: Figure out if needed

        response = await self.get_cluster_positions_client.call_async(
            ClusterInfoArray.Request(),
        )
        clusters: list[ClusterInfo] = response.clusters
        self.get_logger().info(f"get_cluster_positions_client returned")
        # TODO: Do we need to do sampling like what is presented in interbotix_ws/src/interbotix_ros_toolboxes/interbotix_perception_toolbox/interbotix_perception_modules/interbotix_perception_modules/pointcloud.py

        # Filter out clusters that don't match the colour requested for
        filtered_clusters: list[ClusterInfo] = []
        for cluster in clusters:
            if self._matches_colour(colour, cluster.color):
                filtered_clusters.append(cluster)

        if len(filtered_clusters) == 0:
            self.get_logger().warning(f"No clusters found with the colour {colour}")
            return []

        cluster_frame = filtered_clusters[0].frame_id

        try:
            trans = self.tf_buffer.lookup_transform(
                target_frame=reference_frame,
                source_frame=cluster_frame,
                time=Time(),
                timeout=Duration(seconds=5.0)
            )
        except (
            tf2_ros.LookupException,
            tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException
        ):
            self.get_logger().error(
                f"Failed to look up the transform from the reference frame '{reference_frame}' to the target frame '{cluster_frame}'."
            )
            return []
        x = trans.transform.translation.x
        y = trans.transform.translation.y
        z = trans.transform.translation.z
        quaternion = trans.transform.rotation
        rpy = euler_from_quaternion([quaternion.x, quaternion.y, quaternion.z, quaternion.w])
        T_rc = angle_manipulation.pose_to_transformation_matrix([x, y, z, rpy[0], rpy[1], rpy[2]])

        output: list[Position] = []
        for cluster in filtered_clusters:
            p_co = [cluster.position.x, cluster.position.y, cluster.position.z, 1]
            p_ro = numpy.dot(T_rc, p_co)
            position = Position(p_ro[0], p_ro[1], p_ro[2])
            output.append(position)

        return output

    def _matches_colour(self, colour: Colour, rgb) -> bool:
        r = rgb.r/255.0
        g = rgb.g/255.0
        b = rgb.b/255.0

        # Not recommended to use RGB for colour matching as it is affected
        # by shadowing. First convert to HSV
        # Because the viewport sees black, we can't just use hue to detect
        # blue and red since black clusters cause false positive detection

        hue, saturation, value = rgb_to_hsv(r, g, b)
        has_colour = value > 0.2 and saturation > 0.35

        match colour:
            case Colour.BLUE:
                return has_colour and 0.55 < hue < 0.65
            case Colour.YELLOW:
                return has_colour and 0.1 < hue < 0.15
            case Colour.RED:
                return has_colour and (hue < 0.03 or hue > 0.9)
            case _:
                raise NotImplementedError(f"No support yet for colour matching for colour {colour}")

        return False

    @staticmethod
    def _wait_for_service(client):
        discovery_timeout_secs = 10.0
        check_interval_secs = 0.2
        elaped_secs = 0.0

        while elaped_secs < discovery_timeout_secs:
            if client.wait_for_service(timeout_sec=check_interval_secs):
                return
            elaped_secs += check_interval_secs

        if not client.wait_for_service(timeout_sec=0.0):
            raise RuntimeError(
                f"Error waiting for service. Timeout: {elaped_secs:.0f}s, Service: {client.srv_name}"
            )


def main(args = None):
    rclpy.init(args=args)
    node = RX200VisionNode()
    rclpy.spin(node, executor=MultiThreadedExecutor())
    rclpy.shutdown()

if __name__ == '__main__':
    main()