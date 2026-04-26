#!/usr/bin/env python3
"""
SpeedComparator – Auto‑Tuned Kalman Filter (CARLA 0.9.x & ROS 2 Humble)
========================================================================
센서만으로 차량 속도를 추정하고( v̂ ) 시뮬레이터 GT 속도와 비교 로그.

• 입력
  – /carla/ego_vehicle/gnss       (NavSatFix)   20 Hz
  – /carla/ego_vehicle/imu        (Imu)         20 Hz
  – /carla/ego_vehicle/odometry   (Odometry)    20 Hz   ← 평가용(대회 시 주석)

• 출력
  – speed_log.csv : 0.5 s 주기 [gt_speed, kf_speed, error]
  – 콘솔 Info 로그
"""
import math, os, csv, collections, numpy as np, rclpy
from rclpy.node        import Node
from nav_msgs.msg      import Odometry
from sensor_msgs.msg   import NavSatFix, Imu

EARTH_R = 6_378_137.0
D2R     = math.pi / 180.0

# 초기(워밍업 ~2 s) 샘플을 모아 센서 노이즈를 자동 추정
WARMUP_SEC      = 2.0
MAX_VAR_SAMPLES = 100          # 공분산 추정 버퍼 크기

class SpeedComparator(Node):
    def __init__(self):
        super().__init__('speed_comparator')

        # ────── Subscribers ──────
        self.create_subscription(NavSatFix,  '/carla/ego_vehicle/gnss',    self.gps_cb, 10)
        self.create_subscription(Imu,        '/carla/ego_vehicle/imu',     self.imu_cb, 100)
        self.create_subscription(Odometry,   '/carla/ego_vehicle/odometry', self.odom_cb, 10)  # 평가용

        # ────── Kalman Filter (x = [v, b_a]) ──────
        self.x  = np.zeros((2, 1))
        self.P  = np.eye(2) * 1e-3           # 소신 높은 초기 공분산
        self.last_imu_t = None

        # 동적 노이즈 추정용 버퍼
        self.gps_var_buf = collections.deque(maxlen=MAX_VAR_SAMPLES)
        self.acc_var_buf = collections.deque(maxlen=MAX_VAR_SAMPLES)
        self.Q_base = np.diag([1e-4, 1e-5])  # 워밍업 전 임시 과정 잡음
        self.R      = np.array([[0.05**2]])  # 워밍업 전 임시 관측 잡음

        # GPS 이전 샘플
        self.prev_lat = self.prev_lon = None
        self.prev_gps_t = None

        # 평가 GT
        self.gt_speed = None

        # CSV 로그
        path = os.path.join(os.getcwd(), 'speed_log.csv')
        self.csv = open(path, 'w', newline='')
        self.w   = csv.writer(self.csv)
        self.w.writerow(['gt_speed', 'kf_speed', 'error'])
        self.get_logger().info(f'CSV → {path}')

        # 0.5 s 타이머
        self.create_timer(0.5, self.timer_cb)

        # 기동 시각
        self.start_sim_time = None   # 첫 IMU stamp 기준

    # ────────────── Callbacks ──────────────
    @staticmethod
    def haversine(lat1, lon1, lat2, lon2):
        dlat = (lat2 - lat1) * D2R
        dlon = (lon2 - lon1) * D2R
        a = (math.sin(dlat/2)**2 +
             math.cos(lat1*D2R) * math.cos(lat2*D2R) * math.sin(dlon/2)**2)
        return 2 * EARTH_R * math.asin(min(1.0, math.sqrt(a)))

    # ----- GT (평가용) -----
    def odom_cb(self, msg: Odometry):
        v = msg.twist.twist.linear
        self.gt_speed = math.hypot(v.x, math.hypot(v.y, v.z))

    # ----- GPS -----
    def gps_cb(self, msg: NavSatFix):
        lat, lon = msg.latitude, msg.longitude
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        if self.prev_lat is None:
            self.prev_lat, self.prev_lon, self.prev_gps_t = lat, lon, t
            return

        dt = t - self.prev_gps_t
        if dt <= 0.0:   # 역시간 보호
            return

        dist = self.haversine(self.prev_lat, self.prev_lon, lat, lon)
        v_gps = dist / dt

        # 워밍업 동안 R 추정(속도 분산)
        if self.start_sim_time is not None and (t - self.start_sim_time) < WARMUP_SEC:
            self.gps_var_buf.append(v_gps)
            if len(self.gps_var_buf) >= 10:
                self.R = np.array([[np.var(self.gps_var_buf) + 1e-6]])

        # Kalman 측정 업데이트
        H = np.array([[1.0, 0.0]])
        S = H @ self.P @ H.T + self.R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ (np.array([[v_gps]]) - H @ self.x)
        self.P = (np.eye(2) - K @ H) @ self.P

        self.prev_lat, self.prev_lon, self.prev_gps_t = lat, lon, t

    # ----- IMU -----
    def imu_cb(self, msg: Imu):
        a_x = msg.linear_acceleration.x  # +X = 전방
        t   = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        # 첫 IMU → 시뮬레이션 시작 시각 기록
        if self.start_sim_time is None:
            self.start_sim_time = t

        if self.last_imu_t is None:
            self.last_imu_t = t
            return

        dt = t - self.last_imu_t
        self.last_imu_t = t
        if dt <= 0.0:
            return

        # 워밍업 동안 Q 추정(가속도·바이어스 분산)
        if (t - self.start_sim_time) < WARMUP_SEC:
            self.acc_var_buf.append(a_x)
            if len(self.acc_var_buf) >= 10:
                sigma_a = np.var(self.acc_var_buf) + 1e-4
                # 과정 잡음: v 방정식 σ²·dt² ,  b_a 방정식 σ²_ba·dt
                self.Q_base = np.diag([sigma_a * dt**2,  (sigma_a * 1e-2) * dt])

        # ----- 예측 단계 -----
        F = np.array([[1.0, -dt],
                      [0.0,  1.0]])
        B = np.array([[dt],
                      [0.0]])
        Q = self.Q_base
        self.x = F @ self.x + B * a_x
        self.x[0,0] = max(self.x[0,0], 0.0)   # 물리적 속도 >= 0
        self.P = F @ self.P @ F.T + Q

    # ----- Timer 0.5 s -----
    def timer_cb(self):
        v_kf = float(self.x[0,0])
        if self.gt_speed is None:
            self.get_logger().info(f"[KF] {v_kf:6.3f} m/s (GT N/A)")
        else:
            err = v_kf - self.gt_speed
            self.get_logger().info(
                f"KF {v_kf:6.3f} m/s | GT {self.gt_speed:6.3f} m/s | Δ {err:+6.3f}"
            )
            self.w.writerow([f"{self.gt_speed:.4f}",
                             f"{v_kf:.4f}",
                             f"{err:.4f}"])
            self.csv.flush()

    # ----- Clean up -----
    def destroy_node(self):
        try: self.csv.close()
        except: pass
        super().destroy_node()

# ───────────── main ─────────────
def main():
    rclpy.init()
    node = SpeedComparator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

