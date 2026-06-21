import time, os, sys
from media.sensor import *
from media.display import *
from media.media import *

from libs.YbProtocol import YbProtocol
from ybUtils.YbUart import YbUart

uart = YbUart(baudrate=115200)
pto = YbProtocol()

# 显示参数 / Display parameters
DISPLAY_WIDTH = 640   # LCD显示宽度 / LCD display width
DISPLAY_HEIGHT = 480  # LCD显示高度 / LCD display height
# 设置图像处理分辨率常量
# (Set image processing resolution constants)
PICTURE_WIDTH = 320
PICTURE_HEIGHT = 240

# LAB颜色空间阈值 / LAB color space thresholds
# (L Min, L Max, A Min, A Max, B Min, B Max)
THRESHOLDS = [
    (28, 37, -7, 5, -15, 0),    # 红色阈值 / Red threshold
    (42, 100, -128, -17, 6, 66),     # 绿色阈值 / Green threshold
    (43, 99, -43, -4, -56, -7),       # 蓝色阈值 / Blue threshold
    (37, 100, -128, 127, -128, -27),    # 亚博智能Logo的颜色 color of YAHBOOM
    (20, 61, -30, -14, -31, 13)
]

# 全局变量
prev_error = 0
integral = 0
closest_line = None
display_line = None

# ---------------------------------------------------------------------------
# Blob 时序滤波（EMA 指数滑动平均）— 减轻远距离色块帧间抖动
# ---------------------------------------------------------------------------
EMA_ALPHA_POS  = 0.6     # 位置平滑系数（cx/cy），0.6=快速响应，建议 0.5~0.7
EMA_ALPHA_SIZE = 0.0     # 尺寸平滑系数（w/h），0.0=不过滤（面积直接跟 raw）
GAUSSIAN_KERNEL = 1      # 高斯模糊核大小（1=关闭, 2=轻度, 3=更强）。K230 软卷积太慢，默认关

_ema_cx = 0.0
_ema_cy = 0.0
_ema_initialized = False

def ema_smooth(new_val: float, prev_val: float, alpha: float) -> float:
    """单变量 EMA 指数滑动平均"""
    return alpha * new_val + (1.0 - alpha) * prev_val

def ema_reset():
    """重置 EMA 状态（色块丢失后重新捕获时调用）"""
    global _ema_cx, _ema_cy, _ema_initialized
    _ema_cx = 0.0
    _ema_cy = 0.0
    _ema_initialized = False

def scale_coordinates(func_id: int, data_tuple, target_resolution="640x480"):
    # 声明全局变量
    # (Declare global variables)
    global PICTURE_WIDTH, PICTURE_HEIGHT
    """
    将160x120分辨率下的坐标元组等比例缩放到目标分辨率
    (Scale coordinate tuple from 160x120 resolution proportionally to target resolution)

    参数 (Parameters):
        data_tuple: 包含坐标信息的元组 (x1, y1, x2, y2)
                   (Tuple containing coordinate information (x1, y1, x2, y2))
        target_resolution: 目标分辨率，可选 "640x480" 或 "640x480"
                          (Target resolution, optional "640x480" or "640x480")

    返回 (Returns):
        包含缩放后坐标的新元组 (x1, y1, x2, y2, length)
        (New tuple containing scaled coordinates (x1, y1, x2, y2, length))
    """
    # 检查输入类型，确保是至少包含4个元素的元组
    # (Check input type, ensure it's a tuple with at least 4 elements)
    if not isinstance(data_tuple, tuple) or len(data_tuple) < 4:
        raise TypeError(f"期望输入至少包含4个元素的元组，但收到了 {type(data_tuple).__name__}")
        # (Expected a tuple with at least 4 elements, but received {type})

    # 设置原始分辨率
    # (Set source resolution)
    src_width, src_height = PICTURE_WIDTH, PICTURE_HEIGHT

    # 根据目标分辨率参数设置目标宽高
    # (Set target width and height based on target resolution parameter)
    if target_resolution == "640x480":
        dst_width, dst_height = 640, 480
    elif target_resolution == "320x240":
        dst_width, dst_height = 320, 240
    else:
        raise ValueError("不支持的分辨率，请使用 '640x480' 或 '640x480'")
        # (Unsupported resolution, please use '640x480' or '640x480')

    # 计算横向和纵向的缩放比例
    # (Calculate horizontal and vertical scaling ratios)
    scale_x = dst_width / src_width
    scale_y = dst_height / src_height

    if func_id == 1:
                # 从元组中解析坐标点
        # (Extract coordinates from the tuple)
        x, y, w, h, cx, cy = data_tuple[:6]
        # 对坐标进行缩放，并四舍五入保证是整数
        x = round(x * scale_x)
        y = round(y * scale_y)
        w = round(w * scale_x)
        h = round(h * scale_y)
        cx = round(cx * scale_x)
        cy = round(cy * scale_y)
        return (x, y, w, h, cx, cy)
#    # 计算缩放后线段的长度（欧几里得距离）
#    # (Calculate length of scaled line segment (Euclidean distance))
#    dx = scaled_x2 - scaled_x1
#    dy = scaled_y2 - scaled_y1
#    length = round((dx**2 + dy**2)**0.5)

    # 返回缩放后的坐标元组
    # (Return tuple of scaled coordinates)


def pack_yb_protocol(func_id: int, *args) -> bytes:
    """
    通用协议打包函数
    :param func_id: 功能ID
    :param args: 可变数量的参数（x1,y1,x2,y2 或 x,y,w,h 等）
    :return: 打包后的字节流
    """
    HEAD = '$'
    TAIL = '#'

    # 1. 先拼接核心数据（功能ID + 所有参数）
    data_part = ",".join(str(arg) for arg in args)
    core_without_len = f"{func_id},{data_part}"

    # 2. 计算完整帧的长度
    # 帧格式：$长度,功能ID,参数1,参数2...#
    # 先算长度字段占多少位，再算总长度
    temp_len = len(core_without_len)
    # 先假设长度是1位数，算出总长度，再修正
    frame_len = 1 + len(str(temp_len)) + 1 + temp_len + 1  # $ + 长度, + 核心数据 + #
    # 修正：如果frame_len的位数变了，要重新算
    frame_len_str = str(frame_len)
    core_data = f"{frame_len_str},{core_without_len}"
    frame_len = 1 + len(core_data) + 1  # 最终帧长度

    # 3. 拼接完整帧
    frame_str = f"{HEAD}{core_data}{TAIL}"
    frame_bytes = frame_str.encode('ascii')

    # 校验
    if len(frame_bytes) != frame_len:
        raise ValueError(f"帧长度计算错误：预期{frame_len}字节，实际{len(frame_bytes)}字节")

    return frame_bytes



def get_closest_rgb(lab_threshold):
    """根据LAB阈值计算最接近的RGB颜色 / Calculate closest RGB color based on LAB threshold"""
    # 获取LAB空间的中心点值
    l_center = (lab_threshold[0] + lab_threshold[1]) // 2
    a_center = (lab_threshold[2] + lab_threshold[3]) // 2
    b_center = (lab_threshold[4] + lab_threshold[5]) // 2
    return image.lab_to_rgb((l_center,a_center,b_center))

def init_sensor():
    """初始化摄像头 / Initialize camera sensor"""
    sensor = Sensor()
    sensor.reset()
    sensor.set_framesize(chn=CAM_CHN_ID_0, width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT)
    sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_0)
    sensor.set_framesize(chn=CAM_CHN_ID_1, width=PICTURE_WIDTH, height=PICTURE_HEIGHT)
    sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_1)

    return sensor

def init_display():
    """初始化显示 / Initialize display"""
    Display.init(Display.ST7701, to_ide=True)
    MediaManager.init()

def process_blobs(img,img_display, blobs, color):
    """处理检测到的色块，只绘制最大的色块 / Process detected color blobs, draw only the largest one"""
    if not blobs:
        # 如果没有检测到色块，发送停车命令
        uart.send("$0,0#")
        return

    # 找出面积最大的色块
    largest_blob = max(blobs, key=lambda b: b[4])

    x = largest_blob[0]
    y = largest_blob[1]
    w = largest_blob[2]
    h = largest_blob[3]
    cx = largest_blob[5]
    cy = largest_blob[6]

    # ---- EMA 时序平滑：只滑 cx/cy（位置），w/h 跟 raw（面积零延迟）----
    global _ema_cx, _ema_cy, _ema_initialized
    if not _ema_initialized:
        _ema_cx = float(cx)
        _ema_cy = float(cy)
        _ema_initialized = True
    else:
        _ema_cx = ema_smooth(float(cx), _ema_cx, EMA_ALPHA_POS)
        _ema_cy = ema_smooth(float(cy), _ema_cy, EMA_ALPHA_POS)

    # 用平滑后的位置 + raw 尺寸覆盖原始坐标
    cx = int(round(_ema_cx))
    cy = int(round(_ema_cy))
    # w/h 保持 raw，不经过 EMA
    x  = cx - w // 2
    y  = cy - h // 2

    # 只绘制最大的色块（使用平滑后的坐标）
    img.draw_rectangle([x, y, w, h], color=color, thickness=4)
    img.draw_cross(cx, cy, color=color, thickness=2)

    x, y, w, h, cx, cy = scale_coordinates(1,(x, y, w, h, cx, cy))
    pto_blog_data = pack_yb_protocol(1, x, y, w, h, cx, cy)
    print(x,y,w,h,cx, cy)
    uart.send(pto_blog_data)



#    #
#    lines = img.find_line_segments(
#            roi=(x, y, w, h),  # 只在物体里找
##            threshold=30,      # 线条强度阈值
##            theta_margin=10,   # 角度容错
##            rho_margin=10      # 距离容错
#            merge_distance = 10,
#            max_theta_difference = 10
#        )
#    global closest_line
#    global display_line
#    max_length = 0
#    sum_y =0
#    if lines:
#        for line in lines:
#            x1 = line[0]
#            y1 = line[1]
#            x2 = line[2]
#            y2 = line[3]
#            length = line[4]
#            # 取这条线的最低点
##            line_bottom_y = max(y1, y2)
##            line_top_y = min(y1, y2)
#            new_sum_y = round(abs(y1 * y2 )** 0.5)
#            if new_sum_y > sum_y:
#                if length > max_length:
#                    max_length = length
#                    sum_y = new_sum_y
#                    closest_line = line
##       x1 = closest_line[0]
##       y1 = closest_line[1]
##       x2 = closest_line[2]
##       y2 = closest_line[3]
##       pto_lines_data = pack_yb_protocol(1, x1, y1, x2, y2)
##       uart.send(pto_lines_data)
##        print(pto_lines_data)
##       img.draw_line(x1, y1, x2, y2, color=(0, 0, 255), thickness=2)
#        display_line = scale_coordinates(closest_line.line())
#        x1 = display_line[0]
#        y1 = display_line[1]
#        x2 = display_line[2]
#        y2 = display_line[3]
#        pto_lines_data = pack_yb_protocol(2, x1, y1, x2, y2)
#        uart.send(pto_lines_data)
##        print(pto_lines_data)
#        img_display.draw_line(display_line, color=(0, 0, 255), thickness=2)
#        img_display.draw_line(0, 360, DISPLAY_WIDTH, 360, color=(0, 255, 0), thickness=1)












def draw_fps(img, fps):
    """绘制FPS信息 / Draw FPS information"""
    img.draw_string_advanced(0, 0, 30, f'FPS: {fps:.3f}', color=(255, 255, 255))

def main():
    global closest_line
    global display_line
    blob_was_detected = False
    try:
        # 初始化设备 / Initialize devices
        sensor = init_sensor()
        init_display()
        sensor.run()

        clock = time.clock()

        # 选择要检测的颜色索引 (0:红, 1:绿, 2:蓝) / Select color index to detect
        color_index = 4  # 可以修改这个值来选择检测不同的颜色
        threshold = THRESHOLDS[color_index]
        detect_color = get_closest_rgb(threshold)

        while True:
            clock.tick()
            img = sensor.snapshot(chn=CAM_CHN_ID_1)
            img_display = sensor.snapshot(chn=CAM_CHN_ID_0)

            # ---- 高斯模糊预处理：平滑像素边界，减少远距离阈值 flicker ----
            if GAUSSIAN_KERNEL > 1:
                img.gaussian(GAUSSIAN_KERNEL)

            # 检测指定颜色 / Detect specified color
            blobs = img.find_blobs([threshold], merge=True)
            if blobs:
                process_blobs(img,img_display, blobs, detect_color)
                blob_was_detected = True
            elif blob_was_detected:
                # 如果没有检测到色块，发送停车命令 + 重置 EMA
                stop_data = pack_yb_protocol(1, 0, 0, 0, 0, 0, 0)
                uart.send(stop_data)
                print(stop_data)
                blob_was_detected = False
                ema_reset()

            fps = clock.fps()
            draw_fps(img, fps)
#            print(fps)

            # 绘制目标线和当前位置

#            display_line = scale_coordinates(closest_line.line())

            Display.show_image(img,layer=Display.LAYER_OSD3)
            Display.show_image(img_display, layer=Display.LAYER_OSD0)

            time.sleep_us(1)




    except KeyboardInterrupt as e:
        print("用户中断 / User interrupted: ", e)
    except Exception as e:
        print(f"发生错误 / Error occurred: {e}")
    finally:
        if 'sensor' in locals() and isinstance(sensor, Sensor):
            sensor.stop()
        Display.deinit()
        MediaManager.deinit()

if __name__ == "__main__":
    main()
