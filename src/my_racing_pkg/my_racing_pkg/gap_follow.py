import rclpy
from rclpy.node import Node
import numpy as np
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped

class GapFollow(Node):
    def __init__(self):
        super().__init__('gap_follow_node')

        # [1. 파라미터 최적화]
        self.bubble_radius = 0.45   
        self.max_view_dist = 4.0    # 유턴 탈출구를 보기 위해 시야를 4m로 확장
        
        # [2. 속도 설정]
        self.speed_straight = 3.5
        self.speed_hairpin = 0.8    # 유턴 구간 초저속 (확실한 완주)
        
        # [3. 조향 스무딩]
        self.prev_steering_angle = 0.0
        self.smoothing_factor = 0.7 

        self.sub_scan = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.pub_drive = self.create_publisher(AckermannDriveStamped, '/drive', 10)

    def preprocess_lidar(self, ranges):
        ranges = np.array(ranges)
        ranges[np.isinf(ranges)] = 10.0
        ranges[np.isnan(ranges)] = 10.0
        ranges[ranges > self.max_view_dist] = self.max_view_dist
        return ranges

    def find_best_gap(self, free_space_ranges):
        """
        [지능형 탐색] 유턴 구간에서도 길을 잃지 않도록 깊이(Depth) 우선 탐색
        """
        threshold = 1.0 # 좁은 유턴 통로를 인정
        gap_indices = np.where(free_space_ranges >= threshold)[0]
        
        if len(gap_indices) == 0:
            return None, None

        splits = np.split(gap_indices, np.where(np.diff(gap_indices) != 1)[0]+1)
        
        best_gap = None
        max_score = -1.0
        
        for gap in splits:
            if len(gap) == 0: continue
            
            # 유턴 구간은 '깊이'가 깡패입니다.
            depth = np.max(free_space_ranges[gap])
            width = len(gap)
            
            # 깊이에 엄청난 가중치를 주어 유턴 탈출구를 찾게 함
            score = width * (depth ** 3) 
            
            if score > max_score:
                max_score = score
                best_gap = gap
                
        return best_gap[0], best_gap[-1]

    def scan_callback(self, scan_data):
        raw_ranges = np.array(scan_data.ranges)
        proc_ranges = self.preprocess_lidar(raw_ranges)
        
        # --------------------------------------------------------
        # [핵심] 시야각을 220도(약 +-110도)로 대폭 확장
        # 유턴 코너에서 내 뒤쪽으로 꺾인 길까지 감지합니다.
        # --------------------------------------------------------
        fov_rad = np.deg2rad(110) 
        min_idx = int((-fov_rad - scan_data.angle_min) / scan_data.angle_increment)
        max_idx = int((fov_rad - scan_data.angle_min) / scan_data.angle_increment)
        
        min_idx = max(0, min_idx)
        max_idx = min(len(proc_ranges), max_idx)
        view_ranges = proc_ranges[min_idx:max_idx]

        # Safety Bubble
        closest_idx = np.argmin(view_ranges)
        min_dist = view_ranges[closest_idx]
        if min_dist < self.max_view_dist:
            radius_idx = int(np.arctan(self.bubble_radius / (min_dist + 0.001)) / scan_data.angle_increment)
            s = max(0, closest_idx - radius_idx)
            e = min(len(view_ranges), closest_idx + radius_idx)
            view_ranges[s:e] = 0.0

        # Gap 탐색
        start_i, end_i = self.find_best_gap(view_ranges)

        if start_i is not None:
            # 유턴 구간에선 중앙보다 '가장 깊은 점'을 80% 확률로 쫓습니다.
            gap_part = view_ranges[start_i:end_i+1]
            deepest_idx = start_i + np.argmax(gap_part)
            center_idx = (start_i + end_i) / 2
            
            target_local = (0.8 * deepest_idx) + (0.2 * center_idx)
            
            final_idx = min_idx + target_local
            target_angle = final_idx * scan_data.angle_increment + scan_data.angle_min
            
            # [유턴 전용 속도 제어]
            # 핸들을 30도 이상 꺾으면 유턴 상황으로 간주하고 초저속 모드
            if abs(target_angle) > np.deg2rad(30):
                target_speed = self.speed_hairpin
            elif abs(target_angle) > np.deg2rad(15):
                target_speed = 1.5
            else:
                target_speed = self.speed_straight
        else:
            target_angle = 0.0
            target_speed = 0.5

        # 스무딩
        smooth_angle = (self.smoothing_factor * target_angle) + \
                       ((1.0 - self.smoothing_factor) * self.prev_steering_angle)
        self.prev_steering_angle = smooth_angle

        drive_msg = AckermannDriveStamped()
        drive_msg.drive.steering_angle = float(smooth_angle)
        drive_msg.drive.speed = float(target_speed)
        self.pub_drive.publish(drive_msg)

def main(args=None):
    rclpy.init(args=args)
    node = GapFollow()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
