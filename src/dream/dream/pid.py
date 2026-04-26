import carla
import time
import numpy as np
import random

# PID 제어기 클래스
class PIDController:
    def __init__(self, Kp, Ki, Kd):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.prev_error = 0
        self.integral = 0

    def control(self, setpoint, current_value):
        error = setpoint - current_value
        self.integral += error
        derivative = error - self.prev_error
        output = self.Kp * error + self.Ki * self.integral + self.Kd * derivative
        self.prev_error = error
        return output

# Carla 클라이언트 설정
def connect_to_carla():
    client = carla.Client('localhost', 2000)
    client.set_timeout(10.0)
    world = client.get_world()
    return world

# 차량을 랜덤한 위치에 스폰하기
def get_vehicle(world):
    blueprints = world.get_blueprint_library().filter('vehicle')
    vehicle_bp = blueprints[0]  # 첫 번째 차량 선택
    
    # 랜덤 스폰 포인트 가져오기
    spawn_points = world.get_map().get_spawn_points()
    random_spawn_point = random.choice(spawn_points)
    
    # 랜덤 위치에서 차량 스폰
    vehicle = world.spawn_actor(vehicle_bp, random_spawn_point)
    return vehicle

# PID 제어로 차량을 운전하는 메인 루프
def drive_vehicle_with_pid():
    world = connect_to_carla()
    vehicle = get_vehicle(world)
    pid_controller = PIDController(Kp=1.0, Ki=0.1, Kd=0.05)

    # PID 제어기를 위한 목표 속도
    target_speed = 10.0  # m/s
    target_angle = 0.0   # 목표 조향각 (0은 직선 주행)

    try:
        while True:
            current_speed = vehicle.get_velocity()
            speed = np.linalg.norm([current_speed.x, current_speed.y, current_speed.z])
            
            # PID로 속도 제어
            speed_control = pid_controller.control(target_speed, speed)
            throttle = min(max(speed_control, 0), 1)  # 스로틀 값은 0과 1 사이로 설정
            
            # PID로 조향 제어 (단순화를 위해 차량을 직선으로 유지)
            steering_control = pid_controller.control(target_angle, vehicle.get_transform().rotation.yaw)
            steering = min(max(steering_control, -1), 1)  # 조향 값은 -1과 1 사이로 설정

            # 차량에 제어 적용
            vehicle.apply_control(carla.VehicleControl(throttle=throttle, steer=steering))

            time.sleep(0.1)
    finally:
        vehicle.destroy()

if __name__ == '__main__':
    drive_vehicle_with_pid()

