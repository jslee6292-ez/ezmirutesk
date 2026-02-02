import rclpy
from rclpy.node import Node
import numpy as np
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped

class WallFollow(Node):
    def __init__(self):
        super().__init__('wall_follow_node')
        
        # [1. 튜닝 값: 인식 오류를 원천 차단]
        # 목표: "가장 가까운 벽"을 이 거리에 두어라
        self.target_dist = 0.85     
        
        # [2. PID 제어]
        # LookAhead 수학 공식을 뺀 대신, D게인(kd)을 높여서 예측 효과를 냅니다.
        self.kp = 2.5   # P: 벽에서 벗어나면 강하게 복귀
        self.kd = 0.5   # D: 차가 흔들리는 것을 강력하게 억제 (중요!)
        self.prev_error = 0.0

        # [3. 속도 설정]
        self.speed_max = 2.0
        self.speed_corner = 1.0 
        
        # [4. 초기 모드]
        self.current_mode = "LEFT" 

        self.sub_scan = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.pub_drive = self.create_publisher(AckermannDriveStamped, '/drive', 10)

    def get_min_in_sector(self, range_data, start_angle, end_angle):
        """
        특정 각도 범위(Sector) 내에서 '가장 가까운 거리'를 찾습니다.
        차가 회전해도 '벽까지의 최단 거리'는 변하지 않는 원리를 이용합니다.
        """
        # 각도를 인덱스로 변환
        start_idx = int((np.deg2rad(start_angle) - range_data.angle_min) / range_data.angle_increment)
        end_idx = int((np.deg2rad(end_angle) - range_data.angle_min) / range_data.angle_increment)
        
        # 인덱스 순서 정렬 (start가 더 클 수도 있음)
        idx_min = min(start_idx, end_idx)
        idx_max = max(start_idx, end_idx)
        
        # 안전장치
        idx_min = max(0, idx_min)
        idx_max = min(len(range_data.ranges), idx_max)

        # 해당 범위의 데이터 슬라이싱
        sector_ranges = np.array(range_data.ranges[idx_min:idx_max])
        
        # 유효하지 않은 값(inf, nan) 제거
        valid_ranges = sector_ranges[np.isfinite(sector_ranges)]
        
        if len(valid_ranges) == 0:
            return 10.0 # 벽이 안 보임
        
        # 가장 가까운 값 리턴 (이것이 진정한 벽까지의 거리)
        return np.min(valid_ranges)

    def scan_callback(self, scan_data):
        # 1. [섹터 스캔] 점이 아니라 '범위'를 봅니다.
        # 차가 흔들려도 이 값은 안정적입니다.
        # 왼쪽: 45도 ~ 100도 사이 스캔
        left_min_dist = self.get_min_in_sector(scan_data, 45, 100)
        # 오른쪽: -45도 ~ -100도 사이 스캔
        right_min_dist = self.get_min_in_sector(scan_data, -100, -45)

        # 2. [스마트 스위칭]
        switching_threshold = 0.5
        
        # 로직: "확실히 넓은 쪽"으로 가되, 너무 자주 바꾸지 않음
        if self.current_mode == "LEFT":
            if right_min_dist > left_min_dist + switching_threshold:
                self.current_mode = "RIGHT"
        else: # RIGHT
            if left_min_dist > right_min_dist + switching_threshold:
                self.current_mode = "LEFT"

        # 3. [PID 계산 - 훨씬 단순해짐]
        if self.current_mode == "LEFT":
            # 목표는 '왼쪽 최단 거리'를 target_dist로 맞추는 것
            current_dist = left_min_dist
            steering_sign = -1.0 # 왼쪽이 가까우면 오른쪽으로
        else:
            # 목표는 '오른쪽 최단 거리'를 target_dist로 맞추는 것
            current_dist = right_min_dist
            steering_sign = 1.0 # 오른쪽이 가까우면 왼쪽으로

        # 에러 계산 (단순 거리 차이)
        error = self.target_dist - current_dist
        
        # 에러값 폭주 방지 (안전장치)
        error = np.clip(error, -2.0, 2.0)

        error_derivative = error - self.prev_error
        
        # PID 적용
        steering_angle = steering_sign * ((self.kp * error) + (self.kd * error_derivative))
        self.prev_error = error

        # 4. [속도 제어]
        if abs(steering_angle) < np.deg2rad(10):
            speed = self.speed_max
        elif abs(steering_angle) < np.deg2rad(20):
            speed = 1.5
        else:
            speed = self.speed_corner

        drive_msg = AckermannDriveStamped()
        drive_msg.drive.steering_angle = float(steering_angle)
        drive_msg.drive.speed = float(speed)
        self.pub_drive.publish(drive_msg)

def main(args=None):
    rclpy.init(args=args)
    node = WallFollow()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
