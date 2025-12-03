#!/usr/bin/env pybricks-micropython
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, ColorSensor
from pybricks.parameters import Port, Stop, Direction, Color
from pybricks.tools import wait, StopWatch

# ==============================================================================
# 用户配置 (USER CONFIGURATION)
# ==============================================================================

# PID 控制参数 (PID Control Constants)
# 调整这些数值以获得最佳的巡线效果
KP = 1.5   # 比例系数 (Proportional): 决定了针对当前误差的转向力度。数值越大，反应越剧烈。
KI = 0.01  # 积分系数 (Integral): 用于消除微小的稳态误差（通常保持很小）。
KD = 5.0   # 微分系数 (Derivative): 用于抑制震荡（防止机器人左右摇摆）。

# 速度设置 (Speed Settings) - 单位：度/秒
BASE_SPEED = 300       # 直线行驶时的基础速度
MIN_SPEED = 50         # 急转弯时的最低速度
ACCEL = 800            # 加速度

# 传感器权重 (Sensor Weights)
# 根据传感器距离中心的远近来调整权重。
# 负值代表左侧，正值代表右侧。
# 外侧传感器 (1 & 4) 的权重绝对值应该比内侧传感器 (2 & 3) 大，这样当外侧检测到线时会产生更大的误差信号。
W1 = -4.0  # 端口 1 (最左侧)
W2 = -1.0  # 端口 2 (左侧)
W3 = 1.0   # 端口 3 (右侧)
W4 = 4.0   # 端口 4 (最右侧)

# 马达配置 (Motor Configuration)
# "马达正转 -> 车轮反转" 意味着我们需要反转方向信号，或者使用负的速度值。
# 这里我们使用极性乘数 (Polarity Multiplier) 来处理。
# 如果机器人本该前进却后退了，请将这些符号取反 (例如改为 1)。
LEFT_POLARITY = -1
RIGHT_POLARITY = -1

# 光线阈值 (Light Thresholds)
# 强烈建议针对您的具体场地环境校准这些数值。
# WHITE_REF: 白色地面的反射值读数
# BLACK_REF: 黑色线条的反射值读数
WHITE_REF = 90
BLACK_REF = 10

# ==============================================================================
# 初始化 (INITIALIZATION)
# ==============================================================================

ev3 = EV3Brick()

# 初始化马达 (Initialize Motors)
# 左侧车轮: 端口 A 和 端口 C
# 右侧车轮: 端口 B 和 端口 D
try:
    left_motor_A = Motor(Port.A)
    left_motor_C = Motor(Port.C)
    right_motor_B = Motor(Port.B)
    right_motor_D = Motor(Port.D)
except OSError:
    print("请检查马达连接! (Check motor connections!)")
    wait(2000)
    # 为了测试逻辑可以继续，或者取消注释下面这行来退出程序
    # sys.exit()

# 初始化传感器 (Initialize Sensors)
# 端口 1 到 4 分别对应从左到右的顺序
try:
    sensor1 = ColorSensor(Port.S1)
    sensor2 = ColorSensor(Port.S2)
    sensor3 = ColorSensor(Port.S3)
    sensor4 = ColorSensor(Port.S4)
except OSError:
    print("请检查传感器连接! (Check sensor connections!)")
    wait(2000)

# ==============================================================================
# 辅助函数 (HELPER FUNCTIONS)
# ==============================================================================

def drive(left_speed, right_speed):
    """
    驱动函数：同时控制所有4个马达。
    会应用配置好的极性 (Polarity) 来确保方向正确。
    """
    # 应用极性修正方向
    l_cmd = left_speed * LEFT_POLARITY
    r_cmd = right_speed * RIGHT_POLARITY
    
    # 发送速度指令给马达
    left_motor_A.run(l_cmd)
    left_motor_C.run(l_cmd)
    right_motor_B.run(r_cmd)
    right_motor_D.run(r_cmd)

def get_line_error():
    """
    读取所有4个传感器的数值并计算加权误差。
    返回值的范围大致在 min(Weights) 和 max(Weights) 之间。
    0 表示机器人正处于黑线中心。
    """
    # 读取反射值 (0-100)
    # 我们用 100 减去读数，这样“越黑”数值越大 (黑=高值, 白=低值)。
    # 这让数学计算更直观：我们想要追踪“高数值”的黑线。
    s1 = 100 - sensor1.reflection()
    s2 = 100 - sensor2.reflection()
    s3 = 100 - sensor3.reflection()
    s4 = 100 - sensor4.reflection()
    
    # 计算加权平均值
    # 分子: (数值 * 权重) 的总和
    # 分母: 数值的总和 (即看到的总“黑度”)
    
    numerator = (s1 * W1) + (s2 * W2) + (s3 * W3) + (s4 * W4)
    denominator = s1 + s2 + s3 + s4
    
    # 防止除以零错误 (如果机器人被拿起或完全在白地上)
    if denominator < 5:
        return 0
        
    error = numerator / denominator
    return error

# ==============================================================================
# 主循环 (MAIN LOOP)
# ==============================================================================

def main():
    ev3.speaker.beep()
    print("准备开始巡线! (Ready to follow line!)")
    
    # PID 变量初始化
    integral = 0
    last_error = 0
    
    # 计时器，用于控制调试信息的刷新频率
    watch = StopWatch()
    
    while True:
        # 1. 计算误差 (Calculate Error)
        # 获取当前偏离黑线中心的程度
        error = get_line_error()
        
        # 2. PID 计算 (PID Calculation)
        # P 项 (Proportional): 比例项，直接反应当前误差
        p_term = error * KP
        
        # I 项 (Integral): 积分项，累积过去的误差
        # 我们限制积分项的范围 (Clamp)，防止“积分饱和 (Windup)”导致机器人失控
        integral += error
        if integral > 500: integral = 500
        if integral < -500: integral = -500
        i_term = integral * KI
        
        # D 项 (Derivative): 微分项，反应误差的变化率
        # 如果误差正在快速减小，D项会产生反向作用力来减速，防止冲过头
        derivative = error - last_error
        d_term = derivative * KD
        
        # 更新上一次的误差，供下一次循环计算 D 项使用
        last_error = error
        
        # 总转向率 (Total Turn Rate)
        # 正值代表向右转 (如果误差是正的/右侧的)
        # 负值代表向左转
        turn_rate = p_term + i_term + d_term
        
        # 3. 自适应速度控制 (Adaptive Speed Control)
        # 如果我们在急转弯 (turn_rate 很大)，就减速。
        # 如果误差很小 (在直线上)，就全速前进。
        
        # 根据转向幅度计算减速量
        # turn_rate 越大，减速越多。
        # 可以调整乘数 (例如 * 2) 来改变减速的敏感度。
        speed_reduction = abs(turn_rate) * 2
        target_speed = BASE_SPEED - speed_reduction
        
        # 确保速度不低于最低速度，且不会倒车
        if target_speed < MIN_SPEED:
            target_speed = MIN_SPEED
            
        # 4. 马达混合 (Motor Mixing)
        # 向右转: 左轮加速，右轮减速 (差速转向)
        left_speed = target_speed + turn_rate
        right_speed = target_speed - turn_rate
        
        # 应用速度到马达
        drive(left_speed, right_speed)

        # 5. 调试输出 (Debug Output)
        # 每 200ms 更新一次屏幕和终端 (大约每 20 次循环刷新一次)
        # 打印太频繁会拖慢循环速度并导致文字闪烁无法阅读。
        if watch.time() > 200:
            # 清空屏幕
            ev3.screen.clear()
            
            # 打印到 EV3 屏幕 (EV3 Screen)
            ev3.screen.print("Err: {:.2f}".format(error))       # 误差
            ev3.screen.print("Turn: {:.1f}".format(turn_rate))  # 转向率
            ev3.screen.print("Spd: {:.0f}".format(target_speed))# 目标速度
            # 打印4个传感器的原始反射值
            ev3.screen.print("S: {} {} {} {}".format(
                sensor1.reflection(), 
                sensor2.reflection(), 
                sensor3.reflection(), 
                sensor4.reflection()
            ))
            
            # 打印到终端 (Terminal / PC)
            # 格式: E=误差 T=转向 S=速度 [传感器1, 2, 3, 4]
            print("E:{:.2f} T:{:.1f} S:{:.0f} [{},{},{},{}]".format(
                error, turn_rate, target_speed,
                sensor1.reflection(), sensor2.reflection(), 
                sensor3.reflection(), sensor4.reflection()
            ))
            
            # 重置计时器
            watch.reset()
        
        # 小段延时，防止 CPU 占用过高 (可选，但有助于系统稳定)
        wait(10)

if __name__ == "__main__":
    main()
