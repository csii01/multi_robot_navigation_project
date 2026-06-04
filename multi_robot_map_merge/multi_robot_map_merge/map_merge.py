import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import Header
import tf2_ros
import numpy as np
import cv2
import math
import threading
import tf_transformations
import time
try:
    from shapely.geometry import Polygon, Point
    HAVE_SHAPELY = True
except ImportError:
    Polygon = None
    Point = None
    HAVE_SHAPELY = False

class MultiRobotMapMerger(Node):
    def __init__(self):
        super().__init__('multi_robot_map_merger')

        # ========================================================================
        # 1. NODE INITIALIZATION & PARAMETERS
        # ========================================================================
        self.declare_parameter('robot_names', ['robot_1', 'robot_2'])
        self.declare_parameter('tf_publish_frequency', 20.0)
        self.declare_parameter('map_publish_frequency', 1.0)
        self.declare_parameter('visualize', True)
        self.declare_parameter('match_confidence_threshold', 0.6)
        self.declare_parameter('min_map_size', 10000)

        self.robot_names = self.get_parameter('robot_names').get_parameter_value().string_array_value
        self.publish_frequency = self.get_parameter('tf_publish_frequency').get_parameter_value().double_value
        self.map_publish_frequency = self.get_parameter('map_publish_frequency').get_parameter_value().double_value
        self.visualize = self.get_parameter('visualize').get_parameter_value().bool_value
        self.confidence_threshold = self.get_parameter('match_confidence_threshold').get_parameter_value().double_value
        self.min_map_size = self.get_parameter('min_map_size').get_parameter_value().integer_value
        self.use_sim_time = self.get_parameter('use_sim_time').get_parameter_value().bool_value
        
        self.shapely_available = HAVE_SHAPELY
        if not self.shapely_available:
            self.get_logger().warn('shapely is not installed; running in degraded mode.')

        self.add_on_set_parameters_callback(self.update_parameter_callback)

        # ========================================================================
        # 2. DYNAMIC N-ROBOT DICTIONARIES
        # ========================================================================
        self.maps = {name: None for name in self.robot_names}
        self.infos = {name: None for name in self.robot_names}
        self.robot_poses = {name: (0.0, 0.0) for name in self.robot_names}
        self.robot_yaws = {name: 0.0 for name in self.robot_names}
        
        self.proc_images = {}
        self.warped_maps = {}
        self.merged_map_img = None

        self.broadcaster = tf2_ros.TransformBroadcaster(self)
        self.map_publisher = self.create_publisher(OccupancyGrid, '/map', 10)

        # ========================================================================
        # 3. TIMERS & DYNAMIC SUBSCRIBERS 
        # (Generates listeners for 'n' robots)
        # ========================================================================
        self.timer = self.create_timer(1.0 / self.publish_frequency, self.timer_callback)
        self.map_timer = self.create_timer(1.0 / self.map_publish_frequency, self.map_publish_callback)

        self.subs = []
        for name in self.robot_names:
            sub = self.create_subscription(
                OccupancyGrid, 
                f'/{name}/map', 
                lambda msg, robot_name=name: self.dynamic_map_callback(msg, robot_name), 
                10
            )
            self.subs.append(sub)

        if self.visualize:
            self.vis_thread = threading.Thread(target=self.visualization_loop, daemon=True)
            self.vis_thread.start()

    def update_parameter_callback(self, params):
        result = SetParametersResult(successful=True)
        for param in params:
            if param.name == 'match_confidence_threshold' and param.type_ == rclpy.Parameter.Type.DOUBLE:
                self.confidence_threshold = param.value
                self.get_logger().info(f'Updating minimum confidence threshold to {self.confidence_threshold}')
                return result
            elif param.name == 'min_map_size' and param.type_ == rclpy.Parameter.Type.INTEGER:
                self.min_map_size = param.value
                self.get_logger().info(f'Updating minimum map size to {self.min_map_size}')
                return result
        return result

    def dynamic_map_callback(self, msg, robot_name):
        width = msg.info.width
        height = msg.info.height
        data = np.array(msg.data, dtype=np.int8).reshape((height, width))
        img = np.zeros((height, width), dtype=np.uint8)
        img[data == -1] = 127
        img[data == 0] = 255
        img[data > 0] = 0
        
        self.maps[robot_name] = img
        self.infos[robot_name] = msg.info

    def preprocess_image(self, img):
        img = cv2.bitwise_not(img)
        clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        enhanced = clahe.apply(img)
        blurred = cv2.GaussianBlur(enhanced, (3, 3), sigmaX=0.8)
        kernel = np.ones((3, 3), np.uint8)
        inflated = cv2.dilate(blurred, kernel, iterations=1)
        return inflated

    def check_map_overlap_orb(self, img1, img2):
        orb = cv2.ORB_create(1000)
        kp1, des1 = orb.detectAndCompute(img1, None)
        kp2, des2 = orb.detectAndCompute(img2, None)

        if des1 is None or des2 is None:
            return 0.0, None, None, None

        bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
        matches = bf.match(des1, des2)
        if not matches:
            return 0.0, None, None, None

        matches = sorted(matches, key=lambda x: x.distance)
        good_matches = [m for m in matches if m.distance < 60]
        return 0.0, kp1, kp2, good_matches

    # ========================================================================
    # 4. TF BROADCASTER (WORLD -> ROBOT_MAP)
    # ========================================================================
    def timer_callback(self):
        now = self.get_clock().now().to_msg()
        # Broadcast TF for ALL available robots dynamically
        for name in self.robot_names:
            if self.maps.get(name) is not None:
                tf = TransformStamped()
                tf.header.stamp = now
                tf.header.frame_id = 'world'
                tf.child_frame_id = f'{name}/map'
                tf.transform.translation.x = self.robot_poses[name][0]
                tf.transform.translation.y = self.robot_poses[name][1]
                tf.transform.translation.z = 0.0
                q = tf_transformations.quaternion_from_euler(0, 0, self.robot_yaws.get(name, 0.0))
                tf.transform.rotation.x = q[0]
                tf.transform.rotation.y = q[1]
                tf.transform.rotation.z = q[2]
                tf.transform.rotation.w = q[3]
                self.broadcaster.sendTransform(tf)

    # ========================================================================
    # 5. N-ROBOT MAP MERGING ALGORITHM
    # ========================================================================
    def map_publish_callback(self):
        available_robots = [r for r in self.robot_names if self.maps[r] is not None]
        if not available_robots:
            return

        base_robot = available_robots[0]
        res = self.infos[base_robot].resolution
        gap_pixels = int(1.0 / res)

        # Transforms dictionary stores matrices that map robot_i to base_robot's pixel space
        transforms = {}
        transforms[base_robot] = np.array([[1, 0, 0], [0, 1, 0]], dtype=np.float32)
        
        current_fallback_y = self.maps[base_robot].shape[0] + gap_pixels

        img1 = self.preprocess_image(self.maps[base_robot])
        self.proc_images = {base_robot: img1.copy()}
        
        # --- Match every robot against the anchor map (base_robot) ---
        for r_name in available_robots[1:]:
            img2 = self.preprocess_image(self.maps[r_name])
            self.proc_images[r_name] = img2.copy()
            
            confidence, kp1, kp2, good_matches = self.check_map_overlap_orb(img1, img2)
            M = None
            
            if good_matches is not None and len(good_matches) > 0:
                src_pts = np.float32([kp2[m.trainIdx].pt for m in good_matches]).reshape(-1, 1, 2)
                dst_pts = np.float32([kp1[m.queryIdx].pt for m in good_matches]).reshape(-1, 1, 2)
                
                if src_pts.shape[0] >= 3 and dst_pts.shape[0] >= 3:
                    M_est, inliers = cv2.estimateAffinePartial2D(src_pts, dst_pts, method=cv2.RANSAC)
                    
                    if M_est is not None and inliers is not None:
                        if not self.shapely_available:
                            confidence = 0.0
                        else:
                            h1, w1 = img1.shape[:2]
                            h2, w2 = img2.shape[:2]
                            corners2 = np.array([[0, 0], [w2, 0], [w2, h2], [0, h2]], dtype=np.float32).reshape(-1, 1, 2)
                            warped_corners = cv2.transform(corners2, M_est)
                            polygon = Polygon(warped_corners.reshape(-1, 2))
                            
                            overlap_inlier_count = sum(1 for i, m in enumerate(good_matches) if inliers[i] and polygon.contains(Point(kp1[m.queryIdx].pt)))
                            kp1_pts = np.array([kp.pt for kp in kp1])
                            overlap_kp_count = sum(polygon.contains(Point(p)) for p in kp1_pts)

                            if overlap_kp_count > 0:
                                confidence = overlap_inlier_count / overlap_kp_count
                                
                            if (h1*w1) < self.min_map_size or (h2*w2) < self.min_map_size:
                                confidence = 0.0

                        if confidence >= self.confidence_threshold:
                            M = M_est

            if M is not None:
                transforms[r_name] = M
            else:
                transforms[r_name] = np.array([[1, 0, 0], [0, 1, current_fallback_y]], dtype=np.float32)
                current_fallback_y += self.maps[r_name].shape[0] + gap_pixels

        # ========================================================================
        # 6. GLOBAL BOUNDING BOX CALCULATION
        # ========================================================================
        all_corners = []
        for r_name in available_robots:
            h, w = self.maps[r_name].shape
            corners = np.float32([[0, 0], [w, 0], [w, h], [0, h]]).reshape(-1, 1, 2)
            transformed = cv2.transform(corners, transforms[r_name])
            all_corners.append(transformed)
        
        all_corners = np.vstack(all_corners)
        [x_min, y_min] = np.floor(np.min(all_corners, axis=0)[0]).astype(int)
        [x_max, y_max] = np.ceil(np.max(all_corners, axis=0)[0]).astype(int)
        
        canvas_w = x_max - x_min
        canvas_h = y_max - y_min
        canvas = np.full((canvas_h, canvas_w), 127, dtype=np.uint8)

        self.warped_maps = {}

        # ========================================================================
        # 7. WARP & BLEND INTO MEGA-CANVAS
        # ========================================================================
        for r_name in available_robots:
            M = transforms[r_name]
            M_offset = M.copy()
            M_offset[0, 2] -= x_min
            M_offset[1, 2] -= y_min
            
            warped = cv2.warpAffine(self.maps[r_name], M_offset, (canvas_w, canvas_h), flags=cv2.INTER_NEAREST, borderValue=127)
            self.warped_maps[r_name] = warped.copy()
            
            canvas[(canvas == 255) & (warped != 0) & (canvas != 0)] = 255
            canvas[(warped == 255) & (canvas != 0)] = 255
            canvas[(canvas < 100) | (warped < 100)] = 0
            
            # --- Calculate World TF for every robot based on its offset! ---
            origin_px = np.array([[-self.infos[r_name].origin.position.x / res,
                                   -self.infos[r_name].origin.position.y / res]], dtype=np.float32)
            transformed_px = cv2.transform(origin_px[None, :, :], M_offset)[0][0]
            self.robot_poses[r_name] = (transformed_px[0] * res, transformed_px[1] * res)
            self.robot_yaws[r_name] = math.atan2(M_offset[1, 0], M_offset[0, 0])

        kernel = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], dtype=np.uint8)
        canvas = cv2.erode(canvas, kernel, iterations=1)

        self.merged_map_img = canvas.copy()

        # --- Publish the Final Merged Grid ---
        merged_msg = OccupancyGrid()
        merged_msg.header = Header()
        merged_msg.header.stamp = self.get_clock().now().to_msg()
        merged_msg.header.frame_id = 'world'
        merged_msg.info.resolution = res
        merged_msg.info.width = canvas.shape[1]
        merged_msg.info.height = canvas.shape[0]
        merged_msg.info.origin.position.x = 0.0
        merged_msg.info.origin.position.y = 0.0
        merged_msg.info.origin.position.z = 0.0
        merged_msg.info.origin.orientation.w = 1.0

        ros_data = np.full(canvas.shape, -1, dtype=np.int8)
        ros_data[canvas == 255] = 0
        ros_data[canvas == 0] = 100
        merged_msg.data = ros_data.flatten().tolist()
        self.map_publisher.publish(merged_msg)

    # ========================================================================
    # 8. VISUALIZATION & OPENCV UI
    # ========================================================================
    def add_small_pictures(self, img, small_images, width=100):
        if len(img.shape) == 2:
            img = np.dstack((img, img, img))

        x_offset = 10
        y_offset = 10
        row_height = 0

        for small in small_images:
            if small is None:
                continue

            orig_h, orig_w = small.shape[:2]
            scale_factor = width / orig_w
            new_height = int(orig_h * scale_factor)
            small = cv2.resize(small, (width, new_height), interpolation=cv2.INTER_AREA)

            if len(small.shape) == 2:
                small = np.dstack((small, small, small))

            # Wrapping logic for N robots (so it doesn't run off the screen)
            if x_offset + width > img.shape[1]:
                x_offset = 10
                y_offset += row_height + 10
                row_height = 0
                
            if y_offset + new_height > img.shape[0]:
                break # Not enough space to draw more

            row_height = max(row_height, new_height)
            img[y_offset: y_offset + new_height, x_offset: x_offset + width] = small

            cv2.rectangle(img, (x_offset, y_offset), (x_offset + width - 1, y_offset + new_height - 1), (0, 0, 255), 2)
            x_offset += width + 10

        return img

    def visualization_loop(self):
        while rclpy.ok():
            if self.merged_map_img is not None:
                original_height, original_width = self.merged_map_img.shape[:2]
                new_width = 800
                scale_factor = new_width / original_width
                new_height = int(original_height * scale_factor)
                resized_merged_map = cv2.resize(self.merged_map_img, (new_width, new_height), interpolation=cv2.INTER_AREA)
                
                # Gather all images for N robots dynamically
                small_imgs = []
                for name in self.robot_names:
                    if self.maps.get(name) is not None:
                        small_imgs.append(self.maps[name])
                    if self.proc_images.get(name) is not None:
                        small_imgs.append(self.proc_images[name])
                    if self.warped_maps.get(name) is not None:
                        small_imgs.append(self.warped_maps[name])

                result = self.add_small_pictures(resized_merged_map, small_imgs, width = 100)
                cv2.imshow("Map merger", result)

            if cv2.waitKey(30) & 0xFF == ord('q'):
                rclpy.shutdown()
                break
            time.sleep(1.0)

def main(args=None):
    rclpy.init(args=args)
    node = MultiRobotMapMerger()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
    cv2.destroyAllWindows()

if __name__ == '__main__':
    main()