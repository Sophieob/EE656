import math
import statistics
import time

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
from rx200_dealer_interfaces.srv import GetClusterCoordinates, GetClusterTopRotation
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from cv_bridge import CvBridge
from typing import Any
from sensor_msgs.msg import Image, CameraInfo
import cv2
from rclpy.task import Future

GET_CLUSTER_COORDINATES_SRV_NAME: str = "get_cluster_coordinates"
GET_CLUSTER_TOP_ROTATION_SRV_NAME: str = "get_cluster_top_rotation"
RED_HSV0_LOW=numpy.array([0,90,50],dtype=numpy.uint8)
RED_HSV0_HI=numpy.array([5,255,255],dtype=numpy.uint8)
RED_HSV1_LOW=numpy.array([162,90,50],dtype=numpy.uint8)  # red wraps around the end of the hue range
RED_HSV1_HI=numpy.array([179,255,255],dtype=numpy.uint8)
BLUE_HSV_LOW=numpy.array([105,150,60],dtype=numpy.uint8)
BLUE_HSV_HI=numpy.array([120,255,150],dtype=numpy.uint8)
YELLOW_HSV_LOW=numpy.array([18,90,50],dtype=numpy.uint8)
YELLOW_HSV_HI=numpy.array([27,255,255],dtype=numpy.uint8)

class Colour(Enum):
    UNKNOWN = 0
    RED = 1
    YELLOW = 2
    BLUE = 3

REFERENCE_HUES = {
    Colour.RED: 0.0,
    Colour.YELLOW: 0.13,
    Colour.BLUE: 0.59,
}

@dataclass
class Position:
    x: float
    y: float
    z: float

class RX200VisionNode(Node):
    def __init__(self):
        super().__init__('rx200_vision')
        self.create_service(GetClusterCoordinates, GET_CLUSTER_COORDINATES_SRV_NAME, self.handle_get_cluster_coordinates)
        self.create_service(GetClusterTopRotation, GET_CLUSTER_TOP_ROTATION_SRV_NAME, self.handle_get_cluster_top_rotation)


        # Colour classification
        self.declare_parameter("min_saturation", 0.3)
        self.declare_parameter("min_value", 0.2)
        self.declare_parameter("max_hue_difference", 0.05)
        self.declare_parameter("log_colours", False)

        # Averaging several point clouds
        self.declare_parameter("num_samples", 5)
        self.declare_parameter("sample_period", 0.2)
        self.declare_parameter("match_tolerance", 0.02)
        self.declare_parameter("min_match_ratio", 0.6)
        self.declare_parameter("outlier_tolerance", 0.08)

        # Averagig the top-face orientation for the rotaton across several camera images
        self.declare_parameter("rotation_samples", 3)
        self.declare_parameter("rotation_sample_period", 0.07)
        self.declare_parameter("rotation_outlier_deg", 8.0)
        self.declare_parameter("min_contour_area", 150.0)

        # Update to how cubes are found: 
        self.declare_parameter("detection_method", "image")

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

        self.bridge = CvBridge()
        self.latest_img = None
        self.create_subscription(Image, '/camera/camera/color/image_raw', self._get_image_cb, 1, callback_group=ReentrantCallbackGroup())

        # Depth aligned to the colour image
        self.latest_depth = None
        self.camera_info = None
        self.create_subscription(Image, '/camera/camera/aligned_depth_to_color/image_raw', self._get_depth_cb, 1, callback_group=ReentrantCallbackGroup())
        self.create_subscription(CameraInfo, '/camera/camera/aligned_depth_to_color/camera_info', self._get_camera_info_cb, 1, callback_group=ReentrantCallbackGroup())

    def _get_image_cb(self, msg: Image):
        self.latest_img = msg

    def _get_depth_cb(self, msg: Image):
        self.latest_depth = msg

    def _get_camera_info_cb(self, msg: CameraInfo):
        self.camera_info = msg

    async def _set_filter_params(self):
        # Based on the params we set in class
        params = FilterParams.Request()
        params.cluster_max_size = 1000
        params.cluster_min_size = 50
        params.cluster_tol = 0.006
        params.plane_dist_thresh = 0.005
        params.plane_max_iter = 50
        params.ror_min_neighbors = 5
        params.ror_radius_search = 0.01
        params.voxel_leaf_size = 0.004
        params.x_filter_max = 0.5
        params.x_filter_min = -0.5
        params.y_filter_max = 0.5
        params.y_filter_min = -0.5
        params.z_filter_max = 0.75
        params.z_filter_min = 0.25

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

    async def handle_get_cluster_top_rotation(self, request, response):
        try:
            colour = Colour(request.colour_code)
            rotation = await self._get_cluster_top_rotation(colour)
            response.rotation_degrees = rotation
        except Exception as e:
            response.succeeded = False
            response.error = str(e)
            return response

        response.succeeded = True
        return response

    def _get_contours(self, colour: Colour) -> list[Any]:
        if self.latest_img is None:
            raise RuntimeError("No image cached, cant get OpenCV contours")
        
        # bgr = self.bridge.imgmsg_to_cv2(self.latest_img, desired_encoding='bgr8')
        mask = self._get_mask(colour, self.latest_img)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        return contours

    def _get_mask(self, colour: Colour, img_img: Image):
        # HSV mask for one colour in one image
        bgr = self.bridge.imgmsg_to_cv2(img_img, desired_encoding='bgr8')
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)

        mask = None
        match colour:
            case Colour.RED:
                mask0 = cv2.inRange(hsv, RED_HSV0_LOW, RED_HSV0_HI)
                mask1 = cv2.inRange(hsv, RED_HSV1_LOW, RED_HSV1_HI)
                mask = mask0 + mask1
            case Colour.BLUE:
                mask = cv2.inRange(hsv, BLUE_HSV_LOW, BLUE_HSV_HI)
            case Colour.YELLOW:
                mask = cv2.inRange(hsv, YELLOW_HSV_LOW, YELLOW_HSV_HI)
            case _:
                raise NotImplementedError(f"No support for getting masks for colour {colour}")

        # contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        # return contours
        return mask

    async def _sleep(self, seconds: float):
        future = Future()

        def on_timeout():
            timer.cancel()
            future.set_result(None)

        timer = self.create_timer(seconds, on_timeout, callback_group=ReentrantCallbackGroup())
        await future
        self.destroy_timer(timer)

    def _single_rotation(self, colour: Colour):
        # Top-face angle in degrees (-45, 45) from the latest image, or None if the cube isn't visible
        contours = self._get_contours(colour)
        min_area = float(self.get_parameter("min_contour_area").value)
        contours = [c for c in contours if cv2.contourArea(c) >= min_area]
        if not contours:
            return None
        largest_contour = max(contours, key=cv2.contourArea)
        _, _, angle = cv2.minAreaRect(largest_contour)
        # Square looks the same every 90 degrees so transform any angle into -45, 45 (smallest gripper turn)
        return ((angle + 45.0) % 90.0) - 45.0

    async def _get_cluster_top_rotation(self, colour: Colour) -> float:
        num = int(self.get_parameter("rotation_samples").value)
        period = float(self.get_parameter("rotation_sample_period").value)
        angles=[]
        last_stamp = None
        for i in range(num):
            img = self.latest_img
            stamp = None if img is None else (img.header.stamp.sec, img.header.stamp.nanosec)
            if stamp is not None and stamp != last_stamp:
                last_stamp = stamp
                angle = self._single_rotation(colour)
                if angle is not None:
                    angles.append(angle)
            if i < num - 1:
                await self._sleep(period)

        if not angles:
            raise RuntimeError(F"No contours found for colour {colour}, can't determine cluster orientation")

        mean, used = self.average_square_angle(angles, float(self.get_parameter("rotation_outlier_deg").value))
        self.get_logger().info(
            f"Rotation for {colour.name}: {mean:.1f} deg from {len(used)}/{len(angles)} image(s) "
            f"(range {min(used):.1f} to {max(used):.1f})"
        )
        return mean

    @staticmethod
    def average_square_angle(angles: list[float], outlier_deg: float):
        # Average angles of a square which repeatts every 90 degrees 
        def circ_mean(values):
            s = sum(math.sin(math.radians(4 * a)) for a in values)
            c = sum(math.cos(math.radians(4 * a)) for a in values)
            return math.degrees(math.atan2(s, c)) / 4.0

        def diff(a, b): # Find the smallest difference between the two angles
            return abs(((a - b + 45.0) % 90.0) - 45.0)

        first = circ_mean(angles)
        used = [a for a in angles if diff(a, first) <= outlier_deg] or angles
        return circ_mean(used), used

    async def _get_cluster_infos(self, colour: Colour) -> list[ClusterInfo]:
        await self._set_filter_params() # TODO: Figure out if needed
        samples = await self._sample_clusters()
        clusters: list[ClusterInfo] = self._average_clusters(samples)
        self.get_logger().info(f"Averaged {len(clusters)} cluster(s) over {len(samples)} sample(s)")

        if self.get_parameter("log_colours").value:
            self._log_colours(clusters)

        # Filter out clusters that don't match the colour requested for
        filtered_clusters: list[ClusterInfo] = []
        for cluster in clusters:
            if self._matches_colour(colour, cluster.color):
                filtered_clusters.append(cluster)

        return filtered_clusters

    async def _get_clusters(self, reference_frame: str, colour: Colour) -> list[Position]:
        self.get_logger().info(f"get clusters called for colour {colour}")

        # filtered_clusters = await self._get_cluster_infos(colour)
        if self.get_parameter("detection_method").value == "image":
            filtered_clusters = self._image_clusters(colour)
        else:
            filtered_clusters = await self._get_cluster_infos(colour)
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
    
    def _image_clusters(self, colour: Colour) -> list[ClusterInfo]:
        # Colour-first detection
        num = int(self.get_parameter("num_samples").value)
        period = float(self.get_parameter("sample_period").value)
        masks, depths, last_stamp = [], [], None
        for i in range(num):
            img, depth_msg = self.latest_img, self.latest_depth
            if img is not None and depth_msg is not None and self.camera_info is not None:
                stamp = (img.header.stamp.sec, img.header.stamp.nanosec)
                if stamp != last_stamp: # ONly use new frames
                    last_stamp = stamp
                    masks.append(self._get_mask(colour, img) > 0)
                    depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough').astype(numpy.float32) / 1000.0 #mm -> m
                    depth[depth == 0] = numpy.nan # 0 = no depth reading
                    depths.append(depth)
            if i < num - 1:
                time.sleep(period)
        if not masks:
            raise RuntimeError("No colour/depth images recieved, is the camera running with align_depth:=true?")

        # Colour vote: keep pixels that were this colour in enough of the frames
        needed = max(1, math.ceil(float(self.get_parameter("min_match_ratio").value) * len(masks)))
        mask = ((numpy.sum(masks, axis = 0) >= needed) * 255).astype(numpy.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, numpy.ones((3, 3), numpy.uint8)) # Remove specks
        depth = numpy.nanmedian(numpy.stack(depths), axis=0)

        fx, fy = self.camera_info.k[0], self.camera_info.k[4]
        cx, cy = self.camera_info.k[2], self.camera_info.k[5]
        clusters = []
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            if cv2.contourArea(contour) < float(self.get_parameter("min_contour_area").value):
                continue
            blob = numpy.zeros(mask.shape, dtype=numpy.uint8)
            cv2.drawContours(blob, [contour], -1, 255, thickness=cv2.FILLED)
            zs = depth[(blob > 0) & ~numpy.isnan(depth)]
            if len(zs) == 0:
                continue
            m = cv2.moments(contour)
            u, v, z = m["m10"] / m["m00"], m["m01"] / m["m00"], float(numpy.median(zs))
            cluster = ClusterInfo()
            cluster.frame_id = self.latest_depth.header.frame_id
            cluster.position.x, cluster.position.y, cluster.position.z = (u - cx) * z / fx, (v - cy) * z / fy, z
            clusters.append(cluster)
            self.get_logger().info(f"{colour.name} blob at pixel ({u:.0f}, {v:.0f}, depth {z:.3f} m")
        self.get_logger().info(f"Image detection: {len(clusters)} {colour.name} blob(s) from {len(masks)} frame(s)")
        return clusters

    async def _sample_clusters(self) -> list[list[ClusterInfo]]:
        num_samples = int(self.get_parameter("num_samples").value)
        period = float(self.get_parameter("sample_period").value)
        samples = []
        for i in range (num_samples):
            response = await self.get_cluster_positions_client.call_async(ClusterInfoArray.Request())
            samples.append(list(response.clusters))
            if i < num_samples -1:
                await self._sleep(period)
        return samples

    @staticmethod
    def _distance(a, b) -> float:
        return math.sqrt((a.x - b.x) ** 2 + (a.y - b.y) ** 2 + (a.z - b.z) ** 2)

    def _average_clusters(self, samples: list[list[ClusterInfo]]) -> list[ClusterInfo]:
        if not samples:
            return []
        tolerance = float(self.get_parameter("match_tolerance").value)
        min_matches = max(1, math.ceil(float(self.get_parameter("min_match_ratio").value) * len(samples)))
        reference = max(samples, key=len)

        averaged = []
        for ref in reference:
            matches = []
            for clusters in samples:
                nearest = min(clusters, key=lambda c: self._distance(c.position, ref.position), default=None)
                if nearest is not None and self._distance(nearest.position, ref.position) <= tolerance:
                    matches.append(nearest)
            if len(matches) < min_matches:
                self.get_logger().warning("Ignoring a cluster than only appeared n some samples (flicker)")
                continue

            # Position: drop samples far from the median (bad depth frames) then averaging the rest 
            inliers = self.reject_position_outliers(matches, float(self.get_parameter("outlier_tolerance").value))

            #Colour: classify every sample and keep the samples that agree with the majority
            agreeing = self.majority_colour(inliers, self._classify)
            if len(agreeing) < min_matches:
                self.get_logger().warning(
                    f"Ignoring a cluster: only {len(agreeing)} consistent sample(s), need {min_matches}")
                continue
            matches = agreeing

            n = len(matches)
            centre = Position(sum(c.position.x for c in matches) / n, sum(c.position.y for c in matches) / n,
                              sum(c.position.z for c in matches) / n)
            spread_mm = 1000 * max(self._distance(c.position, centre) for c in matches)
            self.get_logger().info(
                f"Cluster at ({centre.x:.3f}, {centre.y:.3f}) "
                f"camera frame: used {n}/{len(samples)} samples, spread {spread_mm:.1f} mm, "
                f"colour {self._classify(matches[0].color).name}")
            avg = ClusterInfo() 
            avg.frame_id = ref.frame_id
            avg.position.x = sum(c.position.x for c in matches) / n  
            avg.position.y = sum(c.position.y for c in matches) / n 
            avg.position.z = sum(c.position.z for c in matches) / n 
            avg.color.r = sum(c.color.r for c in matches) / n
            avg.color.g = sum(c.color.g for c in matches) / n
            avg.color.b = sum(c.color.b for c in matches) / n
            avg.min_z_point.x = sum(c.min_z_point.x for c in matches) / n
            avg.min_z_point.y = sum(c.min_z_point.y for c in matches) / n
            avg.min_z_point.z = sum(c.min_z_point.z for c in matches) / n
            avg.num_points = int(sum(c.num_points for c in matches) / n)
            averaged.append(avg)
        return averaged

    @staticmethod
    def reject_position_outliers(matches: list, tolerance: float) -> list:
        # Keep samples within 'tolerance' metres of the per-axis median position
        if len(matches) < 3:
            return matches
        med_x = statistics.median(c.position.x for c in matches)
        med_y = statistics.median(c.position.y for c in matches)
        med_z = statistics.median(c.position.z for c in matches)
        kept = [c for c in matches
                if math.sqrt((c.position.x - med_x) ** 2 + (c.position.y - med_y) ** 2 + (c.position.z - med_z) ** 2) <=tolerance]
        return kept or matches

    @staticmethod
    def majority_colour(matches: list, classify) -> list:
        # Classify each sample and return the sample which colour is the most commonly known colour
        votes = {}
        for c in matches:
            votes.setdefault(classify(c.color), []).append(c)
        known = {k: v for k, v in votes.items() if k != Colour.UNKNOWN}
        if not known:
            return matches # Nothing classified, leave it to the normal colour check
        return max(known.values(), key=len) 

    @staticmethod
    def _to_hsv(rgb):
        return rgb_to_hsv(rgb.r / 255.0, rgb.g / 255.0, rgb.b / 255.0)

    @staticmethod
    def _hue_distance(a: float, b: float) -> float:
        d = abs(a -b)
        return min(d, 1.0 - d)
    
    def _classify(self, rgb) -> Colour:
        hue, sat, val = self._to_hsv(rgb)
        if sat < self.get_parameter("min_saturation").value or val < self.get_parameter("min_value").value:
            return Colour.UNKNOWN

        best = min(REFERENCE_HUES, key=lambda c: self._hue_distance(hue, REFERENCE_HUES[c]))
        if self._hue_distance(hue, REFERENCE_HUES[best]) > self.get_parameter("max_hue_difference").value:
            return Colour.UNKNOWN
        return best
        
    def _log_colours(self, clusters: list[ClusterInfo]):
        for i, cluster in enumerate(clusters):
            hue, sat, val = self._to_hsv(cluster.color)
            self.get_logger().info(
                f"cluster {i} (camera frame x={cluster.position.x: .3f}, y={cluster.position.y: .3f}) "
                f"h={hue:.3f} s={sat:.2f} v={val:.2f} ->{self._classify(cluster.color).name}"
            )

    def _matches_colour(self, colour: Colour, rgb) -> bool:
        if colour == Colour.UNKNOWN:
            raise NotImplementedError("Ask for a specific colour (red, yellow or blue)")
        return self._classify(rgb) == colour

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