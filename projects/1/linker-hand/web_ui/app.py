from flask import Flask, render_template, jsonify, request, send_file
import subprocess
import os
import re
import glob
from pathlib import Path

app = Flask(__name__)

# 定义工程路径
WORKSPACE_SDK = os.path.expanduser("~/projects/linker-hand/linker_hand_ros2_sdk")
WORKSPACE_SIM = os.path.expanduser("~/projects/linker-hand/linkerhand-sim")

# 存储正在运行的终端进程对象
processes = {
    "sdk": None,
    "sim": None,
    "record": None,
    "replay": None
}

@app.route('/')
def index():
    return render_template('index.html')

@app.route('/media/<path:filename>')
def serve_media(filename):
    artifact_dir = "/home/admi/.gemini/antigravity/brain/2bc2f57d-2016-448e-ac67-7d2321555864"
    return send_file(os.path.join(artifact_dir, filename))

@app.route('/api/get_bags', methods=['GET'])
def get_bags():
    """扫描目录下的 bag 文件"""
    os.chdir(WORKSPACE_SDK)
    bags = glob.glob("lotus_bag_*")
    bags.sort(reverse=True)
    return jsonify({"status": "success", "bags": bags})

@app.route('/api/get_profiles', methods=['GET'])
def get_profiles():
    """返回支持的灵巧手/输入设备配置列表"""
    profiles = [
        {"id": "linker_hand_20dof", "name": "Linker Hand (20 DOF ADC)"},
        {"id": "rode_hand_20dof", "name": "Rode Dexterous Hand (20 DOF)"},
        {"id": "data_glove_14dof", "name": "Standard Data Glove (14 DOF)"},
        {"id": "basic_gripper_6dof", "name": "Basic Gripper (6 DOF)"}
    ]
    return jsonify({"status": "success", "profiles": profiles})

@app.route('/api/hand_config', methods=['GET'])
def get_hand_config():
    """返回请求的灵巧手硬件配置信息 (动态渲染 UI)"""
    profile_id = request.args.get('profile', 'linker_hand_20dof')
    
    if profile_id == 'linker_hand_20dof' or profile_id == 'rode_hand_20dof':
        # 20路 ADC 配置，每根手指4个关节
        fingers = ["大拇指 (Thumb)", "食指 (Index)", "中指 (Middle)", "无名指 (Ring)", "小指 (Pinky)"]
        joints_per_finger = [
            {"suffix": "yaw", "label": "侧摆", "min": -1.0, "max": 1.0},
            {"suffix": "root", "label": "根关节", "min": 0.0, "max": 1.57},
            {"suffix": "middle", "label": "中关节", "min": 0.0, "max": 1.57},
            {"suffix": "tip", "label": "末关节", "min": 0.0, "max": 1.57}
        ]
        joints = []
        for i, f_name in enumerate(["thumb", "index", "middle", "ring", "pinky"]):
            for j, j_info in enumerate(joints_per_finger):
                joints.append({
                    "id": f"{f_name}_{j_info['suffix']}",
                    "name": f"{fingers[i]} {j_info['label']}",
                    "channel": i * 4 + j,
                    "min": j_info['min'],
                    "max": j_info['max']
                })
        config = {
            "brand": profile_id,
            "dof": 20,
            "joints": joints,
            "calibration_steps": [
                {"id": "open", "name": "全掌完全张开", "img": "/media/open_hand_1789632050087.jpg"},
                {"id": "fist", "name": "全掌用力握拳", "img": "/media/fist_hand_1789632082874.jpg"},
                {"id": "yaw_left", "name": "手指极左侧摆", "img": "/media/yaw_left_hand_1789632101813.jpg"},
                {"id": "yaw_right", "name": "手指极右侧摆", "img": "/media/yaw_right_hand_1789632125757.jpg"}
            ]
        }
    elif profile_id == 'data_glove_14dof':
        # 模拟一个 14 自由度的数据手套配置
        joints = []
        for i in range(14):
            joints.append({
                "id": f"sensor_{i}",
                "name": f"Sensor Channel {i}",
                "channel": i,
                "min": 0.0,
                "max": 1.0
            })
        config = {
            "brand": "data_glove_14dof",
            "dof": 14,
            "joints": joints,
            "calibration_steps": [
                {"id": "open", "name": "张开双手", "img": "/media/open_hand_1789632050087.jpg"},
                {"id": "fist", "name": "握紧拳头", "img": "/media/fist_hand_1789632082874.jpg"}
            ]
        }
    else:
        # 默认 6 自由度抓手
        joints = [{"id": f"motor_{i}", "name": f"Motor {i}", "channel": i, "min": -3.14, "max": 3.14} for i in range(6)]
        config = {
            "brand": profile_id,
            "dof": 6,
            "joints": joints,
            "calibration_steps": [{"id": "open", "name": "完全张开", "img": "/media/open_hand_1789632050087.jpg"}]
        }
        
    return jsonify(config)

@app.route('/api/get_ports', methods=['GET'])
def get_ports():
    """扫描系统可用的串口设备"""
    ports = glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*")
    ports.sort()
    # 如果没有找到任何端口，给一个默认提示选项
    if not ports:
        ports = ["未检测到设备 (请检查连接)"]
    return jsonify({"status": "success", "ports": ports})

@app.route('/api/start_sdk', methods=['POST'])
def start_sdk():
    data = request.json or {}
    port = data.get('port', '/dev/ttyUSB0')
    profile = data.get('profile', 'linker_hand_20dof')
    
    if "rode_hand" in profile:
        cmd = f"source {WORKSPACE_SDK}/install/setup.bash && ros2 run rode_hand_control hand_control_node"
        terminal_cmd = f"gnome-terminal -- bash -c \"{cmd}; exec bash\""
        proc = subprocess.Popen(terminal_cmd, shell=True, executable='/bin/bash')
        processes["sdk"] = proc
        return jsonify({"status": "success", "message": f"已启动 Rode 物理引擎 (端口: {port})"})
    else:
        # 修改 launch 文件的端口
        clean_port = str(port).split()[0]
        launch_src = os.path.join(WORKSPACE_SDK, "src/linkerhand-ros2-sdk/linker_hand_ros2_sdk/launch/linker_hand.launch.py")
        launch_install = os.path.join(WORKSPACE_SDK, "install/linker_hand_ros2_sdk/share/linker_hand_ros2_sdk/launch/linker_hand.launch.py")
        
        # 采用纯 Python 更新右手 launch 文件中的 Modbus 串口，彻底避免外部 shell 与 sed 语法错误
        for l_path in [launch_src, launch_install]:
            if os.path.exists(l_path):
                try:
                    with open(l_path, 'r', encoding='utf-8') as f:
                        c = f.read()
                    new_c = re.sub(r'(["\']modbus["\']\s*:\s*["\'])[^"\']*(["\'])', rf'\g<1>{clean_port}\g<2>', c)
                    if new_c != c:
                        with open(l_path, 'w', encoding='utf-8') as f:
                            f.write(new_c)
                except Exception as e:
                    print(f"Failed to patch port for {l_path}: {e}")

        cmd = f"source {WORKSPACE_SDK}/install/setup.bash && ros2 launch linker_hand_ros2_sdk linker_hand.launch.py"
        terminal_cmd = f"gnome-terminal -- bash -c \"{cmd}; exec bash\""
        proc = subprocess.Popen(terminal_cmd, shell=True, executable='/bin/bash')
        processes["sdk"] = proc
        return jsonify({"status": "success", "message": f"已启动 Linker 物理引擎 (端口: {port})"})
    
    return jsonify({"status": "success", "message": f"已启动物理引擎 (端口: {port})"})

@app.route('/api/start_sim', methods=['POST'])
def start_sim():
    cmd = f"source {WORKSPACE_SIM}/install/setup.bash && ros2 launch linker_hand_mujoco_ros2 linker_hand_mujoco_ros2.launch.py headless:=true"
    terminal_cmd = f"gnome-terminal -- bash -c \"{cmd}; exec bash\""
    proc = subprocess.Popen(terminal_cmd, shell=True, executable='/bin/bash')
    processes["sim"] = proc
    
    return jsonify({"status": "success", "message": "已启动数字孪生引擎"})

@app.route('/api/check_calibration', methods=['GET'])
def check_calibration():
    calib_file = os.path.join(WORKSPACE_SDK, "hand_calibration_dual.json")
    exists = os.path.exists(calib_file)
    return jsonify({"status": "success", "exists": exists})

@app.route('/api/calibrate_step', methods=['GET'])
def calibrate_step():
    import socket, struct, subprocess
    
    # 强制查杀可能遗留在后台抢占 UDP 8080 端口的 teleop 进程
    subprocess.run("pkill -f teleop_record_replay.py", shell=True, stderr=subprocess.DEVNULL)
    
    FRAME_HEADER = b"\x55\xAA"
    FRAME_LENGTH = 52
    ADC_COUNT = 20
    avg_vals = [0.0] * ADC_COUNT
    
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.settimeout(5.0)  # 超时时间放长一点，防止真机未就绪
            s.bind(('0.0.0.0', 8080))
            
            buffer = b''
            samples = 0
            
            while samples < 50:
                data, _ = s.recvfrom(1024)
                if not data: continue
                buffer += data
                
                while len(buffer) >= FRAME_LENGTH and samples < 50:
                    if buffer.startswith(b"\x55\xAA") or buffer.startswith(b"\xAA\x55"):
                        frame = buffer[:FRAME_LENGTH]
                        buffer = buffer[FRAME_LENGTH:]
                        data_tuple = struct.unpack('<26H', frame)
                        adc_raw = data_tuple[5:25]
                        
                        for i in range(ADC_COUNT):
                            avg_vals[i] += adc_raw[i]
                            
                        samples += 1
                    else:
                        buffer = buffer[1:]
                        
        result = [round(v / 50.0, 2) for v in avg_vals]
        return jsonify({"status": "success", "data": result})
    except socket.timeout:
        return jsonify({"status": "error", "message": "读取数据超时，请确保手套已连接并供电"}), 500
    except Exception as e:
        return jsonify({"status": "error", "message": str(e)}), 500

@app.route('/api/save_calibration', methods=['POST'])
def save_calibration():
    import json
    data = request.json
    if not data or not all(k in data for k in ['straight', 'fist', 'yaw_left', 'yaw_right']):
        return jsonify({"status": "error", "message": "标定数据不完整"}), 400
        
    val_straight = data['straight']
    val_fist = data['fist']
    val_yaw_left = data['yaw_left']
    val_yaw_right = data['yaw_right']
    
    ADC_COUNT = 20
    calib_min = [0.0] * ADC_COUNT
    calib_max = [0.0] * ADC_COUNT

    for i in range(ADC_COUNT):
        if i % 4 == 0:
            calib_min[i] = val_yaw_left[i]   
            calib_max[i] = val_yaw_right[i]  
        else:
            calib_min[i] = val_straight[i]   
            calib_max[i] = val_fist[i]       

    calib_data = {
        "calib_min": calib_min,
        "calib_max": calib_max,
        "calib_straight": val_straight  
    }
    
    calib_file = os.path.join(WORKSPACE_SDK, "hand_calibration_dual.json")
    with open(calib_file, 'w') as f:
        json.dump(calib_data, f, indent=4)
        
    return jsonify({"status": "success", "message": "标定已保存"})

@app.route('/api/record', methods=['POST'])
def record():
    data = request.json or {}
    profile = data.get('profile', 'linker_hand_20dof')
    
    if "rode_hand" in profile:
        cmd = f"source {WORKSPACE_SDK}/install/setup.bash && cd {WORKSPACE_SDK} && echo -e '1\\nn\\n' | python3 scripts/teleop/teleop_rode.py"
    else:
        cmd = f"source {WORKSPACE_SDK}/install/setup.bash && cd {WORKSPACE_SDK} && echo -e '1\\nn\\n' | python3 scripts/teleop/teleop_record_replay.py"
        
    terminal_cmd = f"gnome-terminal -- bash -c \"{cmd}; exec bash\""
    proc = subprocess.Popen(terminal_cmd, shell=True, executable='/bin/bash')
    processes["record"] = proc
    
    return jsonify({"status": "success", "message": "开始同步遥控与动作录制"})

@app.route('/api/stop_service/<service>', methods=['POST'])
def stop_service(service):
    import subprocess
    if service == 'sdk':
        subprocess.run("pkill -f linker_hand_sdk", shell=True, stderr=subprocess.DEVNULL)
        subprocess.run("pkill -f linker_hand.launch.py", shell=True, stderr=subprocess.DEVNULL)
        msg = "真机驱动已安全终止"
    elif service == 'sim':
        subprocess.run("pkill -f linker_hand_mujoco", shell=True, stderr=subprocess.DEVNULL)
        subprocess.run("pkill -f start_mujoco.launch.py", shell=True, stderr=subprocess.DEVNULL)
        msg = "仿真引擎已安全终止"
    elif service == 'teleop':
        subprocess.run("pkill -f teleop_record_replay.py", shell=True, stderr=subprocess.DEVNULL)
        msg = "遥操节点已安全终止"
    elif service == 'replay':
        subprocess.run("pkill -f teleop_record_replay.py", shell=True, stderr=subprocess.DEVNULL)
        subprocess.run("pkill -f 'ros2 bag'", shell=True, stderr=subprocess.DEVNULL)
        msg = "回放节点已安全终止"
    else:
        return jsonify({"status": "error", "message": "未知服务类型"}), 400
        
    return jsonify({"status": "success", "message": msg})

@app.route('/api/stop_all', methods=['POST'])
def stop_all():
    import subprocess
    # 杀掉真机驱动
    subprocess.run("pkill -f linker_hand_sdk", shell=True, stderr=subprocess.DEVNULL)
    subprocess.run("pkill -f linker_hand.launch.py", shell=True, stderr=subprocess.DEVNULL)
    
    # 杀掉仿真
    subprocess.run("pkill -f linker_hand_mujoco", shell=True, stderr=subprocess.DEVNULL)
    subprocess.run("pkill -f start_mujoco.launch.py", shell=True, stderr=subprocess.DEVNULL)
    
    # 杀掉遥操与回放脚本
    subprocess.run("pkill -f teleop_record_replay.py", shell=True, stderr=subprocess.DEVNULL)
    
    # 杀掉 ros2 bag
    subprocess.run("pkill -f 'ros2 bag'", shell=True, stderr=subprocess.DEVNULL)
    
    return jsonify({"status": "success", "message": "全部业务节点已强制终止清理"})

@app.route('/api/replay', methods=['POST'])
def replay():
    data = request.json
    if not data or 'bag' not in data or 'target' not in data:
        return jsonify({"status": "error", "message": "参数不完整"}), 400
        
    bag_name = data['bag']
    target = data['target']
    
    # 隔离逻辑：根据选择杀掉不需要的节点
    if target == 'sim':
        subprocess.run("pkill -f linker_hand_sdk", shell=True) # 杀掉真机驱动
    elif target == 'real':
        subprocess.run("pkill -f linker_hand_mujoco", shell=True) # 杀掉仿真引擎
        
    # 执行回放，不走原来的菜单，直接跑 ros2 bag play 更加干脆
    cmd = f"source {WORKSPACE_SDK}/install/setup.bash && cd {WORKSPACE_SDK} && ros2 bag play {bag_name}"
    terminal_cmd = f"gnome-terminal -- bash -c \"{cmd}; exec bash\""
    proc = subprocess.Popen(terminal_cmd, shell=True, executable='/bin/bash')
    processes["replay"] = proc
    
    return jsonify({"status": "success", "message": f"正在向 {target} 回放: {bag_name}"})

if __name__ == '__main__':
    print("UI 服务器已启动: http://localhost:5000")
    app.run(host='0.0.0.0', port=5000, debug=True)
