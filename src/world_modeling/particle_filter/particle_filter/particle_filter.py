# MIT License

# Copyright (c) 2020 Hongrui Zheng, Corey Walsh

# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the 'Software'), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:

# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.

# THE SOFTWARE IS PROVIDED 'AS IS', WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

# ros2 python
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.node import Node

# libraries
import numpy as np
import range_libc
import time
from threading import Lock
from particle_filter import utils as Utils

# TF
from tf2_ros import TransformBroadcaster
import tf_transformations

# messages
from std_msgs.msg import String, Header, Float32MultiArray
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point, Pose, PoseStamped, PoseArray, Quaternion, PolygonStamped, Polygon, Point32, PoseWithCovarianceStamped, PointStamped, TransformStamped
from nav_msgs.msg import Odometry
from nav_msgs.srv import GetMap

'''
These flags indicate several variants of the sensor model. Only one of them is used at a time.
'''
VAR_NO_EVAL_SENSOR_MODEL = 0
VAR_CALC_RANGE_MANY_EVAL_SENSOR = 1
VAR_REPEAT_ANGLES_EVAL_SENSOR = 2
VAR_REPEAT_ANGLES_EVAL_SENSOR_ONE_SHOT = 3
VAR_RADIAL_CDDT_OPTIMIZATIONS = 4


class ParticleFiler(Node):
    '''
    This class implements Monte Carlo Localization based on odometry and a laser scanner.
    '''

    def __init__(self):
        super().__init__('particle_filter')

        # declare parameters
        self.declare_parameter('angle_step', 18)
        self.declare_parameter('max_particles', 4000)
        self.declare_parameter('max_viz_particles', 60)
        self.declare_parameter('squash_factor', 2.2)
        self.declare_parameter('max_range', 10)
        self.declare_parameter('theta_discretization', 112)
        self.declare_parameter('range_method', 'rm')
        self.declare_parameter('rangelib_variant', 2)
        self.declare_parameter('fine_timing', 0)
        self.declare_parameter('publish_odom', 1)
        self.declare_parameter('viz', 1)
        self.declare_parameter('z_short', 0.01)
        self.declare_parameter('z_max', 0.07)
        self.declare_parameter('z_rand', 0.12)
        self.declare_parameter('z_hit', 0.75)
        self.declare_parameter('sigma_hit', 8.0)
        self.declare_parameter('motion_dispersion_x', 0.05)
        self.declare_parameter('motion_dispersion_y', 0.025)
        self.declare_parameter('motion_dispersion_theta', 0.25)
        self.declare_parameter('laser_yaw_offset_deg', 0.0)  # lidar's yaw on the car, left positive
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('odometry_topic', '/odom')
        # braking gate: during hard braking the car's nose dips and the lidar reads the floor ahead
        # as a wall, which drags the pose backwards (e7 crashes 2026-11-10/11). Off by default.
        #   forward_mask: ignore the beams within +-braking_gate_forward_deg of straight ahead
        #   skip:         no scan update at all; the particles follow odometry without added noise
        #   side_beams:   drop the beams within +-braking_gate_forward_deg (no vote at all, unlike forward_mask's
        #                 max-range reading) and keep updating with the rest, with the small
        #                 braking_gate_dispersion_* noise. Needs rangelib_variant 2 or 3.
        # True: the scan updates the particles once per new scan; odometry updates in between only move them.
        # False: every odometry update re-scores the newest scan, so a scan counts 1-2 times (odometry
        # 100 Hz, scans 40 Hz), which makes the filter overconfident
        self.declare_parameter('update_on_new_scan_only', False)
        self.declare_parameter('braking_gate_enable', False)
        self.declare_parameter('braking_gate_mode', 'forward_mask')
        self.declare_parameter('braking_gate_decel', 2.0)        # m/s^2 of slowing down that turns it on
        self.declare_parameter('braking_gate_min_speed', 1.0)    # m/s: below this it stays off
        self.declare_parameter('braking_gate_hold_s', 0.3)       # s it stays on after braking eases
        self.declare_parameter('braking_gate_max_s', 1.5)        # s at most per braking event
        self.declare_parameter('braking_gate_forward_deg', 30.0) # forward_mask half angle
        self.declare_parameter('braking_gate_window_s', 0.15)    # s of odometry speed used for the slowing rate
        self.declare_parameter('braking_gate_dispersion_x', 0.01)      # side_beams: m per update
        self.declare_parameter('braking_gate_dispersion_y', 0.015)     # side_beams: m per update
        self.declare_parameter('braking_gate_dispersion_theta', 0.01)  # side_beams: rad per update

        # parameters
        self.ANGLE_STEP           = self.get_parameter('angle_step').value
        self.MAX_PARTICLES        = self.get_parameter('max_particles').value
        self.MAX_VIZ_PARTICLES    = self.get_parameter('max_viz_particles').value
        self.INV_SQUASH_FACTOR    = 1.0 / self.get_parameter('squash_factor').value
        self.MAX_RANGE_METERS     = self.get_parameter('max_range').value
        self.THETA_DISCRETIZATION = self.get_parameter('theta_discretization').value
        self.WHICH_RM             = self.get_parameter('range_method').value
        self.RANGELIB_VAR         = self.get_parameter('rangelib_variant').value
        self.SHOW_FINE_TIMING     = self.get_parameter('fine_timing').value
        self.LASER_YAW_OFFSET     = np.radians(float(self.get_parameter('laser_yaw_offset_deg').value))
        self.PUBLISH_ODOM         = self.get_parameter('publish_odom').value
        self.DO_VIZ               = self.get_parameter('viz').value

        # sensor model constants
        self.Z_SHORT   = self.get_parameter('z_short').value
        self.Z_MAX     = self.get_parameter('z_max').value
        self.Z_RAND    = self.get_parameter('z_rand').value
        self.Z_HIT     = self.get_parameter('z_hit').value
        self.SIGMA_HIT = self.get_parameter('sigma_hit').value

        # motion model constants
        self.MOTION_DISPERSION_X     = self.get_parameter('motion_dispersion_x').value
        self.MOTION_DISPERSION_Y     = self.get_parameter('motion_dispersion_y').value
        self.MOTION_DISPERSION_THETA = self.get_parameter('motion_dispersion_theta').value

        self.NEW_SCAN_ONLY = bool(self.get_parameter('update_on_new_scan_only').value)

        # braking gate
        self.GATE_ENABLE      = bool(self.get_parameter('braking_gate_enable').value)
        self.GATE_MODE        = str(self.get_parameter('braking_gate_mode').value)
        self.GATE_DECEL       = float(self.get_parameter('braking_gate_decel').value)
        self.GATE_MIN_SPEED   = float(self.get_parameter('braking_gate_min_speed').value)
        self.GATE_HOLD_S      = float(self.get_parameter('braking_gate_hold_s').value)
        self.GATE_MAX_S       = float(self.get_parameter('braking_gate_max_s').value)
        self.GATE_FORWARD_RAD = np.radians(float(self.get_parameter('braking_gate_forward_deg').value))
        self.GATE_WINDOW_S    = float(self.get_parameter('braking_gate_window_s').value)
        self.GATE_DISPERSION  = tuple(float(self.get_parameter('braking_gate_dispersion_' + k).value)
                                      for k in ('x', 'y', 'theta'))
        if self.GATE_MODE not in ('forward_mask', 'skip', 'side_beams'):
            self.get_logger().warn("braking_gate_mode '%s' is not forward_mask, skip or side_beams, using forward_mask" % self.GATE_MODE)
            self.GATE_MODE = 'forward_mask'
        if self.GATE_MODE == 'side_beams' and self.RANGELIB_VAR not in (
                VAR_REPEAT_ANGLES_EVAL_SENSOR, VAR_REPEAT_ANGLES_EVAL_SENSOR_ONE_SHOT):
            self.get_logger().warn('braking_gate_mode side_beams needs rangelib_variant %d or %d, using skip' % (
                VAR_REPEAT_ANGLES_EVAL_SENSOR, VAR_REPEAT_ANGLES_EVAL_SENSOR_ONE_SHOT))
            self.GATE_MODE = 'skip'
        self.speed_history = []       # (t, v) from odometry, for the slowing rate
        self.gate_active = False
        self.gate_start = None        # t the current braking event started
        self.gate_until = None        # t the gate stays on until (hold)
        self.gate_spent = False       # max_s reached: wait for braking to ease before re-arming
        self.forward_mask = None      # downsampled beams within the forward half angle
        if self.GATE_ENABLE:
            self.get_logger().info('braking gate on: %s above %.1f m/s^2' % (self.GATE_MODE, self.GATE_DECEL))
        
        # various data containers used in the MCL algorithm
        self.MAX_RANGE_PX = None
        self.odometry_data = np.array([0.0, 0.0, 0.0])
        self.laser = None
        self.iters = 0
        self.map_info = None
        self.map_initialized = False
        self.lidar_initialized = False
        self.new_scan = False         # a scan arrived since the last scan update
        self.odom_initialized = False
        self.last_pose = None
        self.laser_angles = None
        self.downsampled_angles = None
        self.range_method = None
        self.last_time = None
        self.last_stamp = None
        self.first_sensor_update = True
        self.state_lock = Lock()

        # store the latest odom->base_link pose for map->odom computation
        self.odom_pose = None

        # cache this to avoid memory allocation in motion model
        self.local_deltas = np.zeros((self.MAX_PARTICLES, 3))

        # cache this for the sensor model computation
        self.queries = None
        self.ranges = None
        self.tiled_angles = None
        self.sensor_model_table = None

        # particle poses and weights
        self.inferred_pose = None
        self.particle_indices = np.arange(self.MAX_PARTICLES)
        self.particles = np.zeros((self.MAX_PARTICLES, 3))
        self.weights = np.ones(self.MAX_PARTICLES) / float(self.MAX_PARTICLES)

        # initialize the state
        self.smoothing = Utils.CircularArray(10)
        self.timer = Utils.Timer(10)
        # map service client
        self.map_client = self.create_client(GetMap, '/map_server/map')
        self.get_omap()
        self.precompute_sensor_model()
        self.initialize_global()

        # keep track of speed from input odom
        self.current_speed = 0.0

        # Pub Subs
        # these topics are for visualization
        self.pose_pub = self.create_publisher(PoseStamped, '/pf/viz/inferred_pose', 1)
        self.particle_pub = self.create_publisher(PoseArray, '/pf/viz/particles', 1)
        self.pub_fake_scan = self.create_publisher(LaserScan, '/pf/viz/fake_scan', 1)
        # braking gate debug (only while braking_gate_enable): best effort, at most 20 Hz.
        # data = [active, braking, decel m/s^2, speed m/s, speed at window start m/s, window s,
        #         samples in window, spent (max_s reached)]
        self.pub_gate_debug = self.create_publisher(Float32MultiArray, '/debug/pf/braking_gate', qos_profile_sensor_data)
        self.gate_debug_last = 0.0
        self.rect_pub = self.create_publisher(PolygonStamped, '/pf/viz/poly1', 1)

        if self.PUBLISH_ODOM:
            self.odom_pub = self.create_publisher(Odometry, '/pf/pose/odom', 1)

        # these topics are for coordinate space things
        self.pub_tf = TransformBroadcaster(self)

        # these topics are to receive data from the racecar
        self.laser_sub = self.create_subscription(
            LaserScan,
            self.get_parameter('scan_topic').value,
            self.lidarCB,
            1)
        self.odom_sub = self.create_subscription(
            Odometry,
            self.get_parameter('odometry_topic').value,
            self.odomCB,
            1)
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/initialpose',
            self.clicked_pose,
            1)
        self.click_sub = self.create_subscription(
            PointStamped,
            '/clicked_point',
            self.clicked_pose,
            1)

        self.get_logger().info('Finished initializing, waiting on messages...')

    def get_omap(self):
        '''
        Fetch the occupancy grid map from the map_server instance, and initialize the correct
        RangeLibc method. Also stores a matrix which indicates the permissible region of the map
        '''

        while not self.map_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Get map service not available, waiting...')
        req = GetMap.Request()
        future = self.map_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        map_msg = future.result().map
        self.map_info = map_msg.info

        oMap = range_libc.PyOMap(map_msg)
        self.MAX_RANGE_PX = int(self.MAX_RANGE_METERS / self.map_info.resolution)

        # initialize range method
        self.get_logger().info('Initializing range method: ' + self.WHICH_RM)
        if self.WHICH_RM == 'bl':
            self.range_method = range_libc.PyBresenhamsLine(oMap, self.MAX_RANGE_PX)
        elif 'cddt' in self.WHICH_RM:
            self.range_method = range_libc.PyCDDTCast(oMap, self.MAX_RANGE_PX, self.THETA_DISCRETIZATION)
            if self.WHICH_RM == 'pcddt':
                self.get_logger().info('Pruning...')
                self.range_method.prune()
        elif self.WHICH_RM == 'rm':
            self.range_method = range_libc.PyRayMarching(oMap, self.MAX_RANGE_PX)
        elif self.WHICH_RM == 'rmgpu':
            self.range_method = range_libc.PyRayMarchingGPU(oMap, self.MAX_RANGE_PX)
        elif self.WHICH_RM == 'glt':
            self.range_method = range_libc.PyGiantLUTCast(oMap, self.MAX_RANGE_PX, self.THETA_DISCRETIZATION)
        self.get_logger().info('Done loading map')

         # 0: permissible, -1: unmapped, 100: blocked
        array_255 = np.array(map_msg.data).reshape((map_msg.info.height, map_msg.info.width))

        # 0: not permissible, 1: permissible
        self.permissible_region = np.zeros_like(array_255, dtype=bool)
        self.permissible_region[array_255==0] = 1
        self.map_initialized = True

    def compute_map_to_odom(self, map_to_base, odom_to_base):
        '''
        Compute the map->odom transform given:
          map_to_base:  [x, y, theta] - inferred pose of base_link in map frame
          odom_to_base: [x, y, theta] - pose of base_link in odom frame (from odometry)

        Returns [x, y, theta] for the map->odom transform.

        map->odom = map->base_link * inv(odom->base_link)
        '''
        # inverse of odom->base_link
        cos_o = np.cos(odom_to_base[2])
        sin_o = np.sin(odom_to_base[2])
        inv_x = -(cos_o * odom_to_base[0] + sin_o * odom_to_base[1])
        inv_y = (sin_o * odom_to_base[0] - cos_o * odom_to_base[1])
        inv_theta = -odom_to_base[2]

        # compose map->base_link * inv(odom->base_link)
        cos_m = np.cos(map_to_base[2])
        sin_m = np.sin(map_to_base[2])
        mo_x = map_to_base[0] + cos_m * inv_x - sin_m * inv_y
        mo_y = map_to_base[1] + sin_m * inv_x + cos_m * inv_y
        mo_theta = map_to_base[2] + inv_theta

        return np.array([mo_x, mo_y, mo_theta])

    def publish_tf(self, pose, stamp=None):
        '''
        Publish the map->odom transform. This corrects the odometry drift so that
        the full TF chain map->odom->base_link->laser is consistent.
        '''
        if stamp is None:
            stamp = self.get_clock().now().to_msg()

        # need a valid odom pose to compute map->odom
        if self.odom_pose is None:
            return

        # compute map->odom from inferred map->base_link and known odom->base_link
        map_to_odom = self.compute_map_to_odom(pose, self.odom_pose)

        t = TransformStamped()
        # header
        t.header.stamp = stamp
        t.header.frame_id = 'map'
        t.child_frame_id = 'odom'
        # translation
        t.transform.translation.x = map_to_odom[0]
        t.transform.translation.y = map_to_odom[1]
        t.transform.translation.z = 0.0
        q = tf_transformations.quaternion_from_euler(0., 0., map_to_odom[2])
        # rotation
        t.transform.rotation.x = q[0]
        t.transform.rotation.y = q[1]
        t.transform.rotation.z = q[2]
        t.transform.rotation.w = q[3]
        self.pub_tf.sendTransform(t)

        # also publish odometry to facilitate getting the localization pose
        if self.PUBLISH_ODOM:
            odom = Odometry()
            odom.header.stamp = self.get_clock().now().to_msg()
            odom.header.frame_id = 'map'
            odom.pose.pose.position.x = pose[0]
            odom.pose.pose.position.y = pose[1]
            odom.pose.pose.orientation = Utils.angle_to_quaternion(pose[2])
            cov_mat = np.cov(self.particles, rowvar=False, ddof=0, aweights=self.weights).flatten()
            odom.pose.covariance[:cov_mat.shape[0]] = cov_mat
            odom.twist.twist.linear.x = self.current_speed
            self.odom_pub.publish(odom)
        
        return

    def visualize(self):
        '''
        Publish various visualization messages.
        '''
        if not self.DO_VIZ:
            return

        if self.pose_pub.get_subscription_count() > 0 and isinstance(self.inferred_pose, np.ndarray):
            # Publish the inferred pose for visualization
            ps = PoseStamped()
            ps.header.stamp = self.get_clock().now().to_msg()
            ps.header.frame_id = 'map'
            ps.pose.position.x = self.inferred_pose[0]
            ps.pose.position.y = self.inferred_pose[1]
            ps.pose.orientation = Utils.angle_to_quaternion(self.inferred_pose[2])
            self.pose_pub.publish(ps)

        if self.particle_pub.get_subscription_count() > 0:
            # publish a downsampled version of the particle distribution to avoid a lot of latency
            if self.MAX_PARTICLES > self.MAX_VIZ_PARTICLES:
                # randomly downsample particles
                proposal_indices = np.random.choice(self.particle_indices, self.MAX_VIZ_PARTICLES, p=self.weights)
                # proposal_indices = np.random.choice(self.particle_indices, self.MAX_VIZ_PARTICLES)
                self.publish_particles(self.particles[proposal_indices,:])
            else:
                self.publish_particles(self.particles)

        if self.pub_fake_scan.get_subscription_count() > 0 and isinstance(self.ranges, np.ndarray):
            # generate the scan from the point of view of the inferred position for visualization
            self.viz_queries[:,0] = self.inferred_pose[0]
            self.viz_queries[:,1] = self.inferred_pose[1]
            self.viz_queries[:,2] = self.downsampled_angles + self.inferred_pose[2]
            self.range_method.calc_range_many(self.viz_queries, self.viz_ranges)
            self.publish_scan(self.downsampled_angles, self.viz_ranges)

    def publish_particles(self, particles):
        # publish the given particles as a PoseArray object
        pa = PoseArray()
        pa.header.stamp = self.get_clock().now().to_msg()
        pa.header.frame_id = 'map'
        pa.poses = Utils.particles_to_poses(particles)
        self.particle_pub.publish(pa)

    def publish_scan(self, angles, ranges):
        # publish the given angels and ranges as a laser scan message
        ls = LaserScan()
        ls.header.stamp = self.last_stamp
        ls.header.frame_id = 'laser'
        # Jazzy rclpy only accepts Python floats for float32 fields (not numpy scalars or ints)
        ls.angle_min = float(np.min(angles))
        ls.angle_max = float(np.max(angles))
        ls.angle_increment = float(np.abs(angles[0] - angles[1]))
        ls.range_min = 0.0
        ls.range_max = float(np.max(ranges))
        ls.ranges = ranges.tolist()
        self.pub_fake_scan.publish(ls)

    def lidarCB(self, msg):
        '''
        Initializes reused buffers, and stores the relevant laser scanner data for later use.
        '''
        if not isinstance(self.laser_angles, np.ndarray):
            self.get_logger().info('...Received first LiDAR message')
            # Beam angles in the car's frame. The filter never reads the base_link -> laser transform, so a
            # lidar turned on its mount is corrected here, once, from the first scan.
            self.laser_angles = np.linspace(msg.angle_min, msg.angle_max, len(msg.ranges)) + self.LASER_YAW_OFFSET
            self.downsampled_angles = np.copy(self.laser_angles[0::self.ANGLE_STEP]).astype(np.float32)
            self.viz_queries = np.zeros((self.downsampled_angles.shape[0],3), dtype=np.float32)
            self.viz_ranges = np.zeros(self.downsampled_angles.shape[0], dtype=np.float32)
            self.get_logger().info(str(self.downsampled_angles.shape[0]))
            self.forward_mask = np.abs(self.downsampled_angles) < self.GATE_FORWARD_RAD
            self.side_angles = np.ascontiguousarray(self.downsampled_angles[~self.forward_mask])
            if self.GATE_MODE == 'side_beams' and self.side_angles.shape[0] == 0:
                self.get_logger().warn('braking_gate_forward_deg leaves no side beams, using skip')
                self.GATE_MODE = 'skip'
            self.side_ranges = np.zeros(self.side_angles.shape[0]*self.MAX_PARTICLES, dtype=np.float32)

        # store the necessary scanner information for later processing
        ranges = np.array(msg.ranges[::self.ANGLE_STEP], dtype=np.float32)
        # No return: NaN (what /hal/filter_scan's intensity filter leaves for dropped points), inf, or
        # at or below range_min (the Hokuyo's 0 for no echo). Read as a max-range reading, which the
        # sensor model treats as carrying almost no information about the pose.
        no_return = ~np.isfinite(ranges) | (ranges <= msg.range_min)
        ranges[no_return] = self.MAX_RANGE_METERS
        self.downsampled_ranges = ranges
        self.new_scan = True
        self.lidar_initialized = True
        # self.update()

    def odomCB(self, msg):
        '''
        Store deltas between consecutive odometry messages in the coordinate space of the car.

        Odometry data is accumulated via dead reckoning, so it is very inaccurate on its own.
        '''
        position = np.array([
            msg.pose.pose.position.x,
            msg.pose.pose.position.y])

        orientation = Utils.quaternion_to_angle(msg.pose.pose.orientation)
        pose = np.array([position[0], position[1], orientation])
        self.current_speed = msg.twist.twist.linear.x
        if self.GATE_ENABLE:
            self.update_braking_gate(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, self.current_speed)

        if isinstance(self.last_pose, np.ndarray):
            # changes in x,y,theta in local coordinate system of the car
            rot = Utils.rotation_matrix(-self.last_pose[2])
            delta = np.array([position - self.last_pose[0:2]]).transpose()
            local_delta = (rot*delta).transpose()
            
            self.odometry_data = np.array([local_delta[0,0], local_delta[0,1], orientation - self.last_pose[2]])
            self.last_pose = pose
            self.last_stamp = msg.header.stamp
            self.odom_initialized = True
        else:
            self.get_logger().info('...Received first Odometry message')
            self.last_pose = pose

        # store the current odom->base_link pose for map->odom computation
        self.odom_pose = pose

        # this topic is slower than lidar, so update every time we receive a message
        self.update()

    def clicked_pose(self, msg):
        '''
        Receive pose messages from RViz/Foxglove and initialize the particle distribution in response.
        '''
        if isinstance(msg, PointStamped):
            self.initialize_global()
        elif isinstance(msg, PoseWithCovarianceStamped):
            self.initialize_particles_pose(msg.pose.pose)

    def initialize_particles_pose(self, pose):
        '''
        Initialize particles in the general region of the provided pose.
        '''
        self.get_logger().info('SETTING POSE')
        self.get_logger().info(str([pose.position.x, pose.position.y]))
        self.state_lock.acquire()
        self.weights = np.ones(self.MAX_PARTICLES) / float(self.MAX_PARTICLES)
        self.particles[:,0] = pose.position.x + np.random.normal(loc=0.0,scale=0.5,size=self.MAX_PARTICLES)
        self.particles[:,1] = pose.position.y + np.random.normal(loc=0.0,scale=0.5,size=self.MAX_PARTICLES)
        self.particles[:,2] = Utils.quaternion_to_angle(pose.orientation) + np.random.normal(loc=0.0,scale=0.4,size=self.MAX_PARTICLES)
        self.state_lock.release()

    def initialize_global(self):
        '''
        Spread the particle distribution over the permissible region of the state space.
        '''
        self.get_logger().info('GLOBAL INITIALIZATION')
        # randomize over grid coordinate space
        self.state_lock.acquire()
        permissible_x, permissible_y = np.where(self.permissible_region == 1)
        indices = np.random.randint(0, len(permissible_x), size=self.MAX_PARTICLES)

        permissible_states = np.zeros((self.MAX_PARTICLES,3))
        permissible_states[:,0] = permissible_y[indices]
        permissible_states[:,1] = permissible_x[indices]
        permissible_states[:,2] = np.random.random(self.MAX_PARTICLES) * np.pi * 2.0

        Utils.map_to_world(permissible_states, self.map_info)
        self.particles = permissible_states
        self.weights[:] = 1.0 / self.MAX_PARTICLES
        self.state_lock.release()

    def precompute_sensor_model(self):
        '''
        Generate and store a table which represents the sensor model. For each discrete computed
        range value, this provides the probability of measuring any (discrete) range.

        This table is indexed by the sensor model at runtime by discretizing the measurements
        and computed ranges from RangeLibc.
        '''
        self.get_logger().info('Precomputing sensor model')
        # sensor model constants
        z_short = self.Z_SHORT
        z_max   = self.Z_MAX
        z_rand  = self.Z_RAND
        z_hit   = self.Z_HIT
        sigma_hit = self.SIGMA_HIT
        
        table_width = int(self.MAX_RANGE_PX) + 1
        self.sensor_model_table = np.zeros((table_width,table_width))

        t = time.time()
        # d is the computed range from RangeLibc
        for d in range(table_width):
            norm = 0.0
            sum_unkown = 0.0
            # r is the observed range from the lidar unit
            for r in range(table_width):
                prob = 0.0
                z = float(r-d)
                # reflects from the intended object
                prob += z_hit * np.exp(-(z*z)/(2.0*sigma_hit*sigma_hit)) / (sigma_hit * np.sqrt(2.0*np.pi))

                # observed range is less than the predicted range - short reading
                if r < d:
                    prob += 2.0 * z_short * (d - r) / float(d)

                # erroneous max range measurement
                if int(r) == int(self.MAX_RANGE_PX):
                    prob += z_max

                # random measurement
                if r < int(self.MAX_RANGE_PX):
                    prob += z_rand * 1.0/float(self.MAX_RANGE_PX)

                norm += prob
                self.sensor_model_table[int(r),int(d)] = prob

            # normalize
            self.sensor_model_table[:,int(d)] /= norm

        # upload the sensor model to RangeLib for ultra fast resolution
        if self.RANGELIB_VAR > 0:
            self.range_method.set_sensor_model(self.sensor_model_table)

    def motion_model(self, proposal_dist, action, add_noise=True, dispersion=None):
        '''
        The motion model applies the odometry to the particle distribution. Since there the odometry
        data is inaccurate, the motion model mixes in gaussian noise to spread out the distribution.

        Vectorized motion model. Computing the motion model over all particles is thousands of times
        faster than doing it for each particle individually due to vectorization and reduction in
        function call overhead

        dispersion: (x, y, theta) noise per update, instead of motion_dispersion_*.
        
        TODO this could be better, but it works for now
            - fixed random noise is not very realistic
            - ackermann model provides bad estimates at high speed
        '''
        # rotate the action into the coordinate space of each particle
        # t1 = time.time()
        cosines = np.cos(proposal_dist[:,2])
        sines = np.sin(proposal_dist[:,2])

        self.local_deltas[:,0] = cosines*action[0] - sines*action[1]
        self.local_deltas[:,1] = sines*action[0] + cosines*action[1]
        self.local_deltas[:,2] = action[2]

        proposal_dist[:,:] += self.local_deltas
        if not add_noise:
            return
        if dispersion is None:
            dispersion = (self.MOTION_DISPERSION_X, self.MOTION_DISPERSION_Y, self.MOTION_DISPERSION_THETA)
        for k in range(3):
            proposal_dist[:,k] += np.random.normal(loc=0.0,scale=dispersion[k],size=self.MAX_PARTICLES)

    def sensor_model(self, proposal_dist, obs, weights, side_only=False):
        '''
        This function computes a probablistic weight for each particle in the proposal distribution.
        These weights represent how probable each proposed (x,y,theta) pose is given the measured
        ranges from the lidar scanner.

        There are 4 different variants using various features of RangeLibc for demonstration purposes.
        - VAR_REPEAT_ANGLES_EVAL_SENSOR is the most stable, and is very fast.
        - VAR_NO_EVAL_SENSOR_MODEL directly indexes the precomputed sensor model. This is slow
                                   but it demonstrates what self.range_method.eval_sensor_model does
        - VAR_RADIAL_CDDT_OPTIMIZATIONS is only compatible with CDDT or PCDDT, it implments the radial
                                        optimizations to CDDT which simultaneously performs ray casting
                                        in two directions, reducing the amount of work by roughly a third

        side_only: weigh the particles with the beams outside the braking gate's forward angle only
                   (the two VAR_REPEAT_ANGLES variants).
        '''
        
        num_rays = self.downsampled_angles.shape[0]
        # only allocate buffers once to avoid slowness
        if self.first_sensor_update:
            if self.RANGELIB_VAR <= 1:
                self.queries = np.zeros((num_rays*self.MAX_PARTICLES,3), dtype=np.float32)
            else:
                self.queries = np.zeros((self.MAX_PARTICLES,3), dtype=np.float32)

            self.ranges = np.zeros(num_rays*self.MAX_PARTICLES, dtype=np.float32)
            self.tiled_angles = np.tile(self.downsampled_angles, self.MAX_PARTICLES)
            self.first_sensor_update = False

        angles, ranges = self.downsampled_angles, self.ranges
        if side_only:
            angles, ranges = self.side_angles, self.side_ranges
            obs = np.ascontiguousarray(obs[~self.forward_mask])
            num_rays = angles.shape[0]

        if self.RANGELIB_VAR == VAR_RADIAL_CDDT_OPTIMIZATIONS:
            if 'cddt' in self.WHICH_RM:
                self.queries[:,:] = proposal_dist[:,:]
                self.range_method.calc_range_many_radial_optimized(num_rays, self.downsampled_angles[0], self.downsampled_angles[-1], self.queries, self.ranges)

                # evaluate the sensor model
                self.range_method.eval_sensor_model(obs, self.ranges, self.weights, num_rays, self.MAX_PARTICLES)
                # apply the squash factor
                self.weights = np.power(self.weights, self.INV_SQUASH_FACTOR)
            else:
                self.get_logger().info('Cannot use radial optimizations with non-CDDT based methods, use rangelib_variant 2')
        elif self.RANGELIB_VAR == VAR_REPEAT_ANGLES_EVAL_SENSOR_ONE_SHOT:
            self.queries[:,:] = proposal_dist[:,:]
            self.range_method.calc_range_repeat_angles_eval_sensor_model(self.queries, angles, obs, self.weights)
            np.power(self.weights, self.INV_SQUASH_FACTOR, self.weights)
        elif self.RANGELIB_VAR == VAR_REPEAT_ANGLES_EVAL_SENSOR:
            if self.SHOW_FINE_TIMING:
                t_start = time.time()
            # this version demonstrates what this would look like with coordinate space conversion pushed to rangelib
            self.queries[:,:] = proposal_dist[:,:]
            if self.SHOW_FINE_TIMING:
                t_init = time.time()
            self.range_method.calc_range_repeat_angles(self.queries, angles, ranges)
            if self.SHOW_FINE_TIMING:
                t_range = time.time()
            # evaluate the sensor model on the GPU
            self.range_method.eval_sensor_model(obs, ranges, self.weights, num_rays, self.MAX_PARTICLES)
            if self.SHOW_FINE_TIMING:
                t_eval = time.time()
            np.power(self.weights, self.INV_SQUASH_FACTOR, self.weights)
            if self.SHOW_FINE_TIMING:
                t_squash = time.time()
                t_total = (t_squash - t_start) / 100.0

            if self.SHOW_FINE_TIMING and self.iters % 10 == 0:
                self.get_logger().info(str(['sensor_model: init: ', np.round((t_init-t_start)/t_total, 2), 'range:', np.round((t_range-t_init)/t_total, 2), \
                      'eval:', np.round((t_eval-t_range)/t_total, 2), 'squash:', np.round((t_squash-t_eval)/t_total, 2)]))
        elif self.RANGELIB_VAR == VAR_CALC_RANGE_MANY_EVAL_SENSOR:
            # this version demonstrates what this would look like with coordinate space conversion pushed to rangelib
            # this part is inefficient since it requires a lot of effort to construct this redundant array
            self.queries[:,0] = np.repeat(proposal_dist[:,0], num_rays)
            self.queries[:,1] = np.repeat(proposal_dist[:,1], num_rays)
            self.queries[:,2] = np.repeat(proposal_dist[:,2], num_rays)
            self.queries[:,2] += self.tiled_angles

            self.range_method.calc_range_many(self.queries, self.ranges)

            # evaluate the sensor model on the GPU
            self.range_method.eval_sensor_model(obs, self.ranges, self.weights, num_rays, self.MAX_PARTICLES)
            np.power(self.weights, self.INV_SQUASH_FACTOR, self.weights)
        elif self.RANGELIB_VAR == VAR_NO_EVAL_SENSOR_MODEL:
            # this version directly uses the sensor model in Python, at a significant computational cost
            self.queries[:,0] = np.repeat(proposal_dist[:,0], num_rays)
            self.queries[:,1] = np.repeat(proposal_dist[:,1], num_rays)
            self.queries[:,2] = np.repeat(proposal_dist[:,2], num_rays)
            self.queries[:,2] += self.tiled_angles

            # compute the ranges for all the particles in a single functon call
            self.range_method.calc_range_many(self.queries, self.ranges)

            # resolve the sensor model by discretizing and indexing into the precomputed table
            obs /= float(self.map_info.resolution)
            ranges = self.ranges / float(self.map_info.resolution)
            obs[obs > self.MAX_RANGE_PX] = self.MAX_RANGE_PX
            ranges[ranges > self.MAX_RANGE_PX] = self.MAX_RANGE_PX

            intobs = np.rint(obs).astype(np.uint16)
            intrng = np.rint(ranges).astype(np.uint16)

            # compute the weight for each particle
            for i in range(self.MAX_PARTICLES):
                weight = np.product(self.sensor_model_table[intobs,intrng[i*num_rays:(i+1)*num_rays]])
                weight = np.power(weight, self.INV_SQUASH_FACTOR)
                weights[i] = weight
        else:
            self.get_logger().info('PLEASE SET rangelib_variant PARAM to 0-4')

    def MCL(self, a, o, side_only=False):
        '''
        Performs one step of Monte Carlo Localization.
            1. resample particle distribution to form the proposal distribution
            2. apply the motion model
            3. apply the sensor model
            4. normalize particle weights
        side_only (braking gate, side_beams mode): only the side beams, and braking_gate_dispersion_* noise.

        This is in the critical path of code execution, so it is optimized for speed.
        '''
        if self.SHOW_FINE_TIMING:
            t = time.time()
        # draw the proposal distribution from the old particles
        proposal_indices = np.random.choice(self.particle_indices, self.MAX_PARTICLES, p=self.weights)
        proposal_distribution = self.particles[proposal_indices,:]
        if self.SHOW_FINE_TIMING:
            t_propose = time.time()

        # compute the motion model to update the proposal distribution
        self.motion_model(proposal_distribution, a, dispersion=self.GATE_DISPERSION if side_only else None)
        if self.SHOW_FINE_TIMING:
            t_motion = time.time()

        # compute the sensor model
        self.sensor_model(proposal_distribution, o, self.weights, side_only)
        if self.SHOW_FINE_TIMING:
            t_sensor = time.time()

        # normalize importance weights
        self.weights /= np.sum(self.weights)
        if self.SHOW_FINE_TIMING:
            t_norm = time.time()
            t_total = (t_norm - t)/100.0

        if self.SHOW_FINE_TIMING and self.iters % 10 == 0:
            self.get_logger().info(str(['MCL: propose: ', np.round((t_propose-t)/t_total, 2), 'motion:', np.round((t_motion-t_propose)/t_total, 2), \
                  'sensor:', np.round((t_sensor-t_motion)/t_total, 2), 'norm:', np.round((t_norm-t_sensor)/t_total, 2)]))

        # save the particles
        self.particles = proposal_distribution
    
    def MCL_odometry_only(self, a):
        '''
        Braking gate, skip mode: move every particle by the odometry, with no scan update, no
        resampling and no added noise. With the usual motion noise and no scan to pull it back, the
        particle cloud would spread by motion_dispersion_* on every update (0.25 rad of heading at
        50 Hz is ~1.8 rad after a second), so the cloud is moved as it is instead.
        '''
        self.motion_model(self.particles, a, add_noise=False)

    def update_braking_gate(self, t, v):
        '''
        Turns the braking gate on while the car slows by more than braking_gate_decel (m/s^2, from the
        odometry speed over braking_gate_window_s) above braking_gate_min_speed, keeps it on for
        braking_gate_hold_s after, and never longer than braking_gate_max_s per braking event.
        '''
        self.speed_history.append((t, v))
        while len(self.speed_history) > 2 and t - self.speed_history[1][0] >= self.GATE_WINDOW_S:
            self.speed_history.pop(0)
        t0, v0 = self.speed_history[0]
        decel = (v0 - v) / (t - t0) if t - t0 >= 0.5 * self.GATE_WINDOW_S else 0.0
        braking = decel >= self.GATE_DECEL and max(v0, v) >= self.GATE_MIN_SPEED

        if braking and not self.gate_spent:
            if self.gate_start is None:
                self.gate_start = t
            self.gate_until = t + self.GATE_HOLD_S
        active = self.gate_until is not None and t <= self.gate_until
        if active and self.gate_start is not None and t - self.gate_start > self.GATE_MAX_S:
            active = False
            self.gate_spent = True
        if not active:
            # clear the hold: when max_s cut the gate, the hold was still running, so the next message (no longer
            # braking, so gate_spent cleared) turned it back on: a spurious "ON" while stopped (bag 20261113_212243)
            self.gate_until = None
        if not braking:
            self.gate_spent = False
            if not active:
                self.gate_start = None

        if active != self.gate_active:
            self.get_logger().info('braking gate %s (%s, slowing %.1f m/s^2 at %.1f m/s)' % (
                'ON' if active else 'off', self.GATE_MODE, decel, v))
        self.gate_active = active

        if t - self.gate_debug_last >= 0.05 or t < self.gate_debug_last:
            self.gate_debug_last = t
            msg = Float32MultiArray()
            msg.data = [float(active), float(braking), float(decel), float(v), float(v0), float(t - t0),
                        float(len(self.speed_history)), float(self.gate_spent)]
            self.pub_gate_debug.publish(msg)

    def expected_pose(self):
        # returns the expected value of the pose given the particle distribution
        return np.dot(self.particles.transpose(), self.weights)

    def update(self):
        '''
        Apply the MCL function to update particle filter state. 

        Ensures the state is correctly initialized, and acquires the state lock before proceeding.
        '''
        if self.lidar_initialized and self.odom_initialized and self.map_initialized:
            if self.state_lock.locked():
                self.get_logger().info('Concurrency error avoided')
            else:
                self.state_lock.acquire()
                self.timer.tick()
                self.iters += 1

                t1 = time.time()
                observation = np.copy(self.downsampled_ranges).astype(np.float32)
                action = np.copy(self.odometry_data)
                self.odometry_data = np.zeros(3)

                # run the MCL update algorithm (the braking gate, when on, changes what the scan contributes)
                stale = self.NEW_SCAN_ONLY and not self.new_scan
                self.new_scan = False
                if stale:
                    self.MCL_odometry_only(action)   # this scan was already used: only follow the odometry
                elif self.gate_active and self.GATE_MODE == 'skip':
                    self.MCL_odometry_only(action)
                elif self.gate_active and self.GATE_MODE == 'side_beams':
                    self.MCL(action, observation, side_only=True)
                else:
                    if self.gate_active and self.forward_mask is not None:
                        observation[self.forward_mask] = self.MAX_RANGE_METERS
                    self.MCL(action, observation)

                # compute the expected value of the robot pose
                self.inferred_pose = self.expected_pose()
                self.state_lock.release()
                t2 = time.time()

                # publish transformation frame based on inferred pose
                self.publish_tf(self.inferred_pose, self.last_stamp)

                # this is for tracking particle filter speed
                ips = 1.0 / (t2 - t1)
                self.smoothing.append(ips)
                if self.iters % 10 == 0:
                    self.get_logger().info(str(['iters per sec:', int(self.timer.fps()), ' possible:', int(self.smoothing.mean())]))

                self.visualize()


def main(args=None):
    rclpy.init(args=args)
    pf = ParticleFiler()
    rclpy.spin(pf)

if __name__ == '__main__':
    main()
