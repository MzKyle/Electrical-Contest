#例程序使用OpenMV4Plus均可
import sensor, image, time
from pyb import millis, Pin,LED ,Timer
import pyb
from machine import UART
from pyb import Servo
sensor.reset()
sensor.set_hmirror(False)
sensor.set_vflip(False)
sensor.set_transpose(False)
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.VGA)
clock = time.clock()
#设置频率，初始化定时器4，将其设置为50HZ，也就是说一个PWM周期为20ms
#TIM4 = Timer(4, freq=50)
#生成50HZ方波，使用TIM4，channels 1，2分别是1.5ms脉宽,对应舵机90度
#ch1 = TIM4.channel(1, Timer.PWM, pin=Pin("P7"), pulse_width=0)       #X旋转舵机
#ch2 = TIM4.channel(2, Timer.PWM, pin=Pin("P8"), pulse_width=0)       #Y俯仰舵机
#P9_Out = Pin('P9', Pin.OUT_PP)
P6_In  = Pin('P6',Pin.IN,Pin.PULL_DOWN)     #P6,下拉输入        接按键
red_led = LED(1)
green_led = LED(2)
blue_led = LED(3)
laser_H = pyb.Pin(pyb.Pin.board.P0, pyb.Pin.OUT_PP)
laser_L = pyb.Pin(pyb.Pin.board.P1, pyb.Pin.OUT_PP)
#pitch = Servo(1)
TIM4 = Timer(4, freq=50)
pitch = TIM4.channel(1, Timer.PWM, pin=Pin("P7"), pulse_width=0)
yaw=UART(3,115200)
#**********************************修改区域*******************************************
#画面相关的参数     固定      可修改
#640 480
#sensor.set_windowing([180,130,240,240])          #识别画面大小，[起始点x，起始点y，长度，宽度]，太大帧率低
sensor.set_windowing([65,15,360,320])
sensor.set_vflip(True)                          #垂直翻转，openmv倒装，则为True，正装为False
sensor.set_hmirror(True)                        #水平翻转，openmv倒装，则为True，正装为False

#颜色阈值，可以宽泛一些。如果效果不好，则自行调阈值     固定      可修改
#thr_write = (50, 88, -128, 127, -128, 127)     #白色阈值
thr_write =(47, 100, -128, 127, -128, 127)
#thr_black = (0, 49, -128, 127, -128, 127)       #黑色阈值
thr_black =(0, 43, -128, 127, -128, 127)
#thr_purple = (0, 100, 10, 28, -78, -15)       #紫色阈值（紫外线激光点）
thr_purple=(0, 100, 13, 23, -39, -19)

#硬件相关参数     固定      可修改
x_servo = 270                                   #x舵机类型，如果使用270度舵机，把此值改为270
y_servo = 180                                   #y舵机类型，如果使用270度舵机，把此值改为270
laser_flag  = 1                                 #激光标志：0追踪到输出低电平，1追踪到输出高电平

#控制相关参数     固定      可修改
x_direction = 1                                 #x旋转舵机，如果发现识别到目标，反而远离目标则改为1
#x_angle_limit = [50,180]                        #x旋转舵机的限制最大、最小角度，[min，max]
x_angle_limit = [10,200]
y_direction = 1                                 #y上下舵机，如果发现识别到目标，反而远离目标则改为1
#y_angle_limit = [0,180]                         #y上下舵机的限制最大、最小角度，[min，max]
y_angle_limit = [80,90]
#start_angle = [110,95]                           #初始舵机角度，最好在该角度下黑框在视野中心，[x角度,y角度]
start_angle = [110,85]
#start_angle = [110,85]
#trace_point = [116,85]                         #追踪目标点，该应为激光点在图像里面的坐标，[x,y]
trace_point = [249,157]

x_err_index = [50, 40, 30, 20, 10,  5,   2]     #x距离，追踪目标点与黑框中心点的像素点距离
#x_add_index = [0.4,0.3,0.2,0.1,0.05,0.03,0.02]  #x舵机角度增量，与x距离一一对应，根据距离调节舵机的角度增量
x_add_index = [0.8,0.6,0.4,0.2,0.1,0.06,0.04]
y_err_index = [50, 40, 30, 20, 10,  5,   2]     #y距离，追踪目标点与黑框中心点的像素点距离
#y_add_index = [0.3,0.2,0.1,0.1,0.05,0.03,0.02]  #y舵机角度增量，与y距离一一对应，根据距离调节舵机的角度增量
y_add_index = [0.6,0.4,0.2,0.2,0.1,0.06,0.04]
scan_speed = 4.0
#scan_speed = 0.7                                #云台扫描速度，如果扫描太快识别不到，降低该值
leser_sensitivity = 15                          #激光灵敏度，数值越大越灵敏
work_delay = 10                                 #启动延迟时间，单位ms

dbug = 0                                        #dbug模式，0:正常运行 1:只识别追踪 2:不追踪，舵机为初始角度

#**********************************修改区域END*******************************************

#程序相关变量     变化      不可修改
target = [0,0]                      #目标坐标，自动计算
purple_point = [0,0]                #紫色激光点坐标,自动计算
distance = [0,0]                    #激光点与中心的距离
add_angle = [0,0]                   #舵机增量角度
now_servo = [0,0]                   #当前舵机角度
flag = [0,0]                        #检测成功标志，前者为激光，后者为中心点，检测成功为1，否则为0
count = 0                           #计数，无目标时云台要旋转寻找目标
direction = [0,0]                   #旋转方向，在寻找目标时来回旋转的方向确定
work_flag = 0                       #工作标志，按键按下切换

#----------------------------------------------------------------
#矩形阈值
min_rect_size_w = 80
min_rect_size_h = 65
max_rect_size_w = 250
max_rect_size_h = 190

aspect_ratio_min = 0.5
aspect_ratio_max = 1.5

#------------------------------------------------------

prev_rect = None  # 用于跟踪上一帧的矩形
rect_history = []  # 矩形中心点历史位置
max_history = 20    # 最大历史记录数量

#预测
def predict_next_position(history):
    """基于历史位置预测下一位置"""
    if len(history) < 2:
        return history[-1] if history else None

    # 简单线性预测
    x1, y1 = history[-2]
    x2, y2 = history[-1]
    dx = x2 - x1
    dy = y2 - y1

    return (x2 + dx, y2 + dy)

#控制舵机驱动函数，输入舵机角度
def servo_ctrl(angle_x, angle_y):
    #1000对应0.5ms,舵机0°
    #ch1.pulse_width(int(1000+4000*angle_x/x_servo))
    #ch2.pulse_width(int(1000+4000*angle_y/y_servo))
    pw = int(500 + 2000 * angle_x / x_servo)
    cmd = "#001P{:04d}T0010!".format(pw)
    yaw.write(cmd)
    #pitch.pulse_width(int(500+2000*angle_y/y_servo))
    pitch.pulse_width(int(1000+4000*angle_y/y_servo))
    print(angle_x,angle_y)

def Laser_On():
    laser_H.high()
    laser_L.low()

def Laser_Off():
    laser_H.low()
    laser_L.low()


#控制激光亮灭函数
def leser_ctrl(input):
    #if input:
    Laser_On()#输出亮激光信号
    #else:
    #    Laser_Off()#输出灭激光信号

#x增量计算函数，根据输入激光点与中心点的x距离，计算出云台x舵机调节的增量，输出要增加的角度
def x_trace_add(distance):
        if distance == 1000.0:
            return scan_speed;         #特定的量，云台扫描使用这个角度增量
        elif distance == -1000.0:
            return -scan_speed;         #特定的量，云台扫描使用这个角度增量
        else:
            for i in range(len(x_err_index)):
                if distance > x_err_index[i]:   #正值
                    return x_add_index[i]
                elif distance < -x_err_index[i]: #负值
                    return -x_add_index[i]
        return 0.0;

#y增量计算函数，根据输入激光点与中心点的y距离，计算出云台y舵机调节的增量，输出要增加的角度
def y_trace_add(distance):
        for i in range(len(y_err_index)):
            if distance > y_err_index[i]:   #正值
                return y_add_index[i]
            elif distance < -y_err_index[i]: #负值
                return -y_add_index[i]
        return 0.0;


servo_ctrl(start_angle[0],start_angle[1])
leser_ctrl(1)
now_servo[0] = start_angle[0]
now_servo[1] = start_angle[1]


blue_led.on()
while(P6_In.value() == 0): #没有按键按下，等待按键按下启动
    clock.tick()
    img = sensor.snapshot()
    work_flag = 0
blue_led.off()
work_flag = 1
time.sleep_ms(work_delay)


while(work_flag):

    timer = millis()
    clock.tick()

    img = sensor.snapshot()
    black_blobs = img.find_blobs([thr_black], merge =False) #找黑框
    if black_blobs:  #如果有目标
        #找紫色激光点
        purple_blobs = img.find_blobs([thr_purple], merge=True)
        if purple_blobs:
            for blob in purple_blobs:
                purple_point = [blob[5], blob[6]]   #激光中心点
                flag[0] = 1 #激光点检测成功标志置1
                break
        else:
            flag[0] = 0 #激光点检测成功标志置0
        #寻找中心点
        for single_black_blob in black_blobs:
            #找到的目标中，符合阈值的面积和总的区域之间的比值。因为黑框内部不是黑色，所以这个比值不会很大。
            if single_black_blob.pixels() / (single_black_blob.w()*single_black_blob.h()) < 0.3:
                #img.draw_rectangle(single_black_blob.rect(),color=(0,255,255))#绘制符合条件的区域
                if (single_black_blob.w() < min_rect_size_w or single_black_blob.h() < min_rect_size_h or
                    single_black_blob.w() > max_rect_size_w or single_black_blob.h() > max_rect_size_h):
                    continue

                # 宽高比
                aspect_ratio = single_black_blob.w() / single_black_blob.h()
                if not (aspect_ratio_min < aspect_ratio < aspect_ratio_max):
                    continue

                #在区域内找白色
                write_blobs = img.find_blobs([thr_write],area_threshold=2,roi =single_black_blob.rect(), merge =False)
                if write_blobs:#如果有目标
                    largest_white = max(write_blobs, key=lambda b: b.area())#找到最大的块
                    #绘制黑框的中心点
                    #判断条件1：黑色区域面积和白色区域面积的比例；判断条件2：黑框和白色区域中心坐标的差值
                    if (2 < largest_white.pixels() / single_black_blob.pixels() < 4) and\
                        abs( largest_white.cx() - single_black_blob.cx() ) < 10 and \
                        abs( largest_white.cy() - single_black_blob.cy() ) < 10 :
                        target = [largest_white.cx(), largest_white.cy()] #白色区域中心坐标
                        img.draw_cross(target,color=(255,0,0),thickness=3) #绘制在画布上
                        flag[1] = 1 #中心点检测成功标志置1
                        green_led.on()
                        break
                    else:
                        if rect_history:
                            predicted = predict_next_position(rect_history)
                            if predicted:
                                c_x, c_y = predicted
                                img.draw_cross(c_x, c_y, color=(0, 0, 255), size=10)  # 红色表示预测点
                            green_led.off()
                            flag[1] = 0 #中心点检测成功标志置0
                            green_led.off()
                            flag[1] = 0 #中心点检测成功标志置0
                else:
                    green_led.off()
                    flag[1] = 0 #中心点检测成功标志置0
            else:
                flag[1] = 0 #中心点检测成功标志置0
    else:
        flag[1] = 0 #中心点检测成功标志置0
        flag[0] = 0 #激光点检测成功标志置0

    #计算误差距离
    if flag[1] == 1 and dbug != 2:      #有中心点，并且不是不追踪模式时，追踪目标点
        count = 0;      #把计数清零，避免误识别后进入扫描模式
        distance[0] = trace_point[0] - target[0]
        distance[1] = trace_point[1] - target[1]
        if abs(distance[0]) < leser_sensitivity and abs(distance[1]) < leser_sensitivity:#追踪到亮激光
            leser_ctrl(1)       #开启激光
        else:
            leser_ctrl(0)       #关闭激光
    elif flag[1] == 0 and dbug == 0:      #无中心点，并且是正常模式时，进入扫描模式寻找中心点
        if count > 20:
            leser_ctrl(0)       #关闭激光

            if direction[0] == 0:      #正向自增，增X旋转
                distance[0] = 1000
            elif direction[0] == 1:      #反向自增，增X旋转
                distance[0] = -1000

            if now_servo[0] >= x_angle_limit[1]:        #x到达最大角度，翻转方向
                if x_direction:
                    direction[0] = 1
                else:
                    direction[0] = 0
            elif now_servo[0] <= x_angle_limit[0]:      #x到达最小角度，翻转方向
                if x_direction:
                    direction[0] = 0
                else:
                    direction[0] = 1

            distance[1] = 0                 #pitch不自增，直接定角度，距离需要设为0
            now_servo[1] = start_angle[1]   #pitch角度设为初始角度

        elif count < 50:
            count = count+1
        else:
            distance[0] = 0
            distance[1] = 0
    else:
        distance[0] = 0
        distance[1] = 0

    #根据中心距离计算舵机增量
    add_angle[0] = x_trace_add(distance[0])
    add_angle[1] = y_trace_add(distance[1])
    #将舵机角度增量加到当前舵机角度
    if x_direction:
        now_servo[0] = now_servo[0] + add_angle[0]
    else:
        now_servo[0] = now_servo[0] - add_angle[0]

    if y_direction:
        now_servo[1] = now_servo[1] + add_angle[1]
    else:
        now_servo[1] = now_servo[1] - add_angle[1]

    #角度限幅
    if now_servo[0] > x_angle_limit[1]:
        now_servo[0] = x_angle_limit[1]
    elif now_servo[0] < x_angle_limit[0]:
        now_servo[0] = x_angle_limit[0]

    if now_servo[1] > y_angle_limit[1]:
        now_servo[1] = y_angle_limit[1]
    elif now_servo[1] < y_angle_limit[0]:
        now_servo[1] = y_angle_limit[0]
    #舵机执行
    if dbug != 2:       #不是不追踪模式时，舵机计算出结果控制
        servo_ctrl(now_servo[0],now_servo[1])

    #如需提高帧率，注释掉print
    # print('舵机X角度',now_servo[0],'舵机Y角度',now_servo[1],'激光标志',flag[0],'中心点标志',flag[1],'目标',target,'激光点',purple_point)
    # timer = millis() - timer
    # print('用时',timer,'实时帧速',1000/timer,'平均帧速',clock.fps())