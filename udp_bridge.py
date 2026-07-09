import socket
import threading
import time
import sys
import subprocess
import re
import argparse

if sys.stdout is not None and hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
if sys.stderr is not None and hasattr(sys.stderr, "reconfigure"):
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")

# ================= 配置区域 =================
# 脚本接收手机 App 指令的端口。App 的“小车 IP/端口”填电脑 IP:6666。
APP_LISTEN_PORT = 6666
# 脚本接收小车回传的端口。固件当前把 #IPS#/#MAP#/#POS#/PONG 发到电脑:8087。
CAR_LISTEN_PORT = 8087
# 手机 App 接收数据的端口
APP_TARGET_PORT = 8087
# 小车 WiFi 模块接收数据的端口
CAR_PORT = 6666
# Socket 绑定地址。0.0.0.0 表示所有本机网卡都接收。
BIND_IP = "0.0.0.0"
# 主动扫描一轮后的休息时间
SCAN_INTERVAL_SEC = 2.0
# 是否禁用主动 PING 扫描，仅依赖 ARP 或手动 --car-ip
SCAN_ENABLED = True
# 记录多少个手机源端口。APP 主 socket 和 PING 测试临时 socket 可能不同。
MAX_PHONE_PORTS = 8

# 小车 WiFi 模块的 MAC 地址（用于 ARP 查找）
# 根据用户提供的信息: SEEKFREE_WIFI_SPI_V2  192.168.137.107  9c:13:9e:c7:6a:c0
CAR_MAC_ADDRESS = "9c-13-9e-c6-b4-b4" # 注意 ARP 命令输出的格式可能为 '-'

# Windows 移动热点通常使用的网段前缀
HOTSPOT_PREFIX = "192.168.137."
# USB 网络共享通常使用的网段前缀 (仅作参考，脚本会自动学习)
USB_PREFIX = "192.168.42." 

# ================= 全局状态 =================
car_ip = None           # 小车 IP (连接到电脑热点的设备)
phone_ip = None         # 手机 IP (通过 USB 连接电脑的设备)
phone_ports = set()     # 手机可能同时有主 socket(8087) 和连接测试临时 socket
stop_event = threading.Event()
app_sock = None
car_sock = None

# ================= 日志去重工具 =================
print_lock = threading.Lock()
last_log_msg = None
last_log_count = 0
last_log_time = 0

def log(msg, dedup=False):
    """
    线程安全的日志打印函数
    :param msg: 消息内容
    :param dedup: 是否启用去重（适合高频重复消息）
    """
    global last_log_msg, last_log_count, last_log_time
    
    # 如果没有 stdout（例如无控制台模式），则不输出日志
    if sys.stdout is None:
        return
    
    with print_lock:
        # 去除开头结尾的换行符
        clean_msg = msg.strip()
        current_time = time.time()
        
        # 如果是重复消息，且启用去重
        if dedup and clean_msg == last_log_msg:
            last_log_count += 1
            # 缩短刷新间隔（0.2s）
            if current_time - last_log_time > 0.2:
                # 构造带计数的新消息
                # \033[A 上移一行，\r 回到行首
                sys.stdout.write(f"\033[A\r{clean_msg} [x{last_log_count}]\n")
                sys.stdout.flush()
                last_log_time = current_time
        else:
            # 打印新消息
            sys.stdout.write(clean_msg + "\n")
            sys.stdout.flush()
            
            # 更新状态
            if dedup:
                last_log_msg = clean_msg
                last_log_count = 1
                last_log_time = current_time
            else:
                last_log_msg = None
                last_log_count = 0
                last_log_time = 0

def get_local_ips():
    """获取本机所有 IPv4 地址，帮助用户识别。"""
    ip_set = set()
    try:
        hostname = socket.gethostname()
        infos = socket.getaddrinfo(hostname, None)
        for info in infos:
            ip = info[4][0]
            if ":" not in ip:
                ip_set.add(ip)
    except Exception as e:
        pass

    try:
        output = subprocess.check_output("ipconfig", shell=True).decode("gbk", errors="ignore")
        for ip in re.findall(r"IPv4[^\r\n:]*:\s*(\d{1,3}(?:\.\d{1,3}){3})", output):
            ip_set.add(ip)
    except Exception:
        pass

    return sorted(ip_set)

def find_car_ip_by_arp():
    """通过 ARP 表查找指定 MAC 地址的 IP"""
    try:
        # 执行 arp -a 命令
        output = subprocess.check_output("arp -a", shell=True).decode('gbk', errors='ignore')
        
        # 查找 MAC 地址对应的 IP
        # 格式示例: 192.168.137.107       9c-13-9e-c7-6a-c0     静态
        # 正则表达式匹配 IP 和 MAC
        # 注意：Windows arp -a 输出的 MAC 地址分隔符通常是 '-'
        
        # 将 MAC 地址格式标准化为 arp -a 输出的格式 (xx-xx-xx-xx-xx-xx)
        target_mac = CAR_MAC_ADDRESS.lower().replace(':', '-')
        
        for line in output.splitlines():
            line = line.strip().lower()
            if target_mac in line:
                # 提取 IP 地址
                match = re.search(r'(\d{1,3}\.\d{1,3}\.\d{1,3}\.\d{1,3})', line)
                if match:
                    return match.group(1)
    except Exception as e:
        print(f"[!] ARP 查找失败: {e}")
    return None

def create_udp_socket(bind_ip, port):
    """创建并绑定 UDP socket。"""
    udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    udp_sock.bind((bind_ip, port))
    return udp_sock

def parse_args():
    parser = argparse.ArgumentParser(
        description="手机 APP <-> RT1064 WiFi-SPI UDP 双端口中继"
    )
    parser.add_argument("--app-listen-port", type=int, default=APP_LISTEN_PORT,
                        help="电脑接收手机 APP 指令的端口，默认 6666")
    parser.add_argument("--car-listen-port", type=int, default=CAR_LISTEN_PORT,
                        help="电脑接收小车回传的端口，默认 8087")
    parser.add_argument("--app-target-port", type=int, default=APP_TARGET_PORT,
                        help="手机 APP 接收回传的端口，默认 8087")
    parser.add_argument("--car-port", type=int, default=CAR_PORT,
                        help="小车 WiFi 模块接收指令的端口，默认 6666")
    parser.add_argument("--car-ip", default=None,
                        help="手动指定小车 IP；不填则优先 ARP，再扫描热点网段")
    parser.add_argument("--phone-ip", default=None,
                        help="手动指定手机 IP；不填则收到 APP 指令后自动学习")
    parser.add_argument("--car-mac", default=CAR_MAC_ADDRESS,
                        help="小车 WiFi 模块 MAC，用于 ARP 查找")
    parser.add_argument("--hotspot-prefix", default=HOTSPOT_PREFIX,
                        help="电脑热点网段前缀，默认 192.168.137.")
    parser.add_argument("--bind-ip", default=BIND_IP,
                        help="本机绑定地址，默认 0.0.0.0")
    parser.add_argument("--no-scan", action="store_true",
                        help="禁用主动 PING 扫描，仅使用 ARP 或 --car-ip")
    return parser.parse_args()

def apply_args(args):
    global APP_LISTEN_PORT, CAR_LISTEN_PORT, APP_TARGET_PORT, CAR_PORT
    global BIND_IP, CAR_MAC_ADDRESS, HOTSPOT_PREFIX, SCAN_ENABLED
    global car_ip, phone_ip

    APP_LISTEN_PORT = args.app_listen_port
    CAR_LISTEN_PORT = args.car_listen_port
    APP_TARGET_PORT = args.app_target_port
    CAR_PORT = args.car_port
    BIND_IP = args.bind_ip
    CAR_MAC_ADDRESS = args.car_mac.lower().replace(":", "-")
    HOTSPOT_PREFIX = args.hotspot_prefix
    SCAN_ENABLED = not args.no_scan
    car_ip = args.car_ip
    phone_ip = args.phone_ip

def scan_for_car():
    """后台线程：主动扫描热点网段寻找小车"""
    global car_ip
    log(f"[-] 启动后台扫描线程...")
    
    if not SCAN_ENABLED:
        log("[-] 主动扫描已禁用，仅等待 ARP/手动 IP/小车回传")
        return

    # 创建一个临时的 socket 用于发送探测包
    scanner = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    scanner.settimeout(0.05)
    
    while not stop_event.is_set():
        if car_ip is None:
            # 1. 尝试通过 ARP 表查找小车 IP
            found_ip = find_car_ip_by_arp()
            if found_ip:
                log(f"[+] 通过 ARP 表找到小车: {found_ip}")
                car_ip = found_ip
                # 发送一个 PING 包以触发双向通信
                try:
                    scanner.sendto(b"PING", (car_ip, CAR_PORT))
                except:
                    pass
            else:
                # 2. 如果 ARP 没找到，扫描整个热点网段。Windows 热点 DHCP 不只会分配 2-20/100-110。
                scan_ranges = [range(2, 255)]
                for r in scan_ranges:
                    for i in r:
                        if stop_event.is_set() or car_ip: break
                        target = f"{HOTSPOT_PREFIX}{i}"
                        try:
                            scanner.sendto(b"PING", (target, CAR_PORT))
                        except:
                            pass
                        time.sleep(0.02)
            
            # 休息一下再扫
            time.sleep(SCAN_INTERVAL_SEC)
        else:
            # 如果已经找到小车，定期检查它是否还在 ARP 表中或者是否响应
            # 这里简单地每隔一段时间发个心跳保活
            time.sleep(5)
            
    scanner.close()

def is_loopback_ip(ip):
    return ip.startswith("127.") or ip == "::1"

def should_learn_car_ip(src_ip, local_ips):
    """只从真实热点来源学习小车 IP，避免把 Windows/NAT 显示的本机地址学成小车。"""
    return src_ip.startswith(HOTSPOT_PREFIX) and src_ip not in local_ips and not is_loopback_ip(src_ip)

def is_bridge_self_target(ip, port, local_ips):
    return ip in local_ips and port in (APP_LISTEN_PORT, CAR_LISTEN_PORT)

def forward_car_to_phone(data, source_name, src_ip, src_port, local_ips):
    global car_ip, phone_ip, phone_ports

    if should_learn_car_ip(src_ip, local_ips):
        if car_ip != src_ip:
            car_ip = src_ip
            log(f"\n[+] 收到小车数据，更新小车 IP: {car_ip}:{src_port}")
    elif src_ip in local_ips:
        log(f"[i] {source_name} 收到小车回传，本机/NAT 显示来源为 {src_ip}:{src_port}，继续转发", dedup=True)

    if phone_ip:
        targets = set(phone_ports)
        targets.add(APP_TARGET_PORT)
        forwarded_ports = []
        for port in sorted(targets):
            if is_bridge_self_target(phone_ip, port, local_ips):
                log(f"[i] 跳过本机回环目标 {phone_ip}:{port}，避免小车回传打回本脚本", dedup=True)
                continue
            app_sock.sendto(data, (phone_ip, port))
            forwarded_ports.append(port)
        if forwarded_ports:
            log(f"[CAR->{phone_ip}:{forwarded_ports}] {len(data)} bytes via {source_name}", dedup=True)
        else:
            log("[!] 收到小车数据，但所有手机目标都指向本机监听口，已跳过以避免回环。请检查 App/--phone-ip。", dedup=True)
    else:
        log("[!] 收到小车数据，但未知手机 IP。请先用 App 发送指令。", dedup=True)

def forward_phone_to_car(data, source_name, src_ip, src_port):
    global car_ip, phone_ip, phone_ports

    if is_loopback_ip(src_ip):
        log(f"[i] 忽略本机回环测试数据: {src_ip}:{src_port}", dedup=True)
        return

    if phone_ip != src_ip:
        phone_ip = src_ip
        log(f"\n[+] 收到手机数据，更新手机 IP: {phone_ip}:{src_port}")
        phone_ports.clear()
    phone_ports.add(src_port)
    if len(phone_ports) > MAX_PHONE_PORTS:
        phone_ports = set(sorted(phone_ports)[-MAX_PHONE_PORTS:])

    if car_ip:
        car_sock.sendto(data, (car_ip, CAR_PORT))
        log(f"[PHONE->{car_ip}:{CAR_PORT}] {len(data)} bytes via {source_name}", dedup=True)
    else:
        log("[!] 收到手机数据，但尚未找到小车 IP...", dedup=True)

def recv_loop(sock_obj, source_name, role, local_ips):
    global car_ip, phone_ip, phone_ports

    while not stop_event.is_set():
        try:
            data, addr = sock_obj.recvfrom(4096)
            src_ip = addr[0]
            src_port = addr[1]

            # 不再按来源 IP 猜方向：多网卡/NAT 情况下小车回传可能显示成本机 IP。
            # 6666 监听口只收手机命令，8087 监听口只收小车回传。
            if role == "car":
                forward_car_to_phone(data, source_name, src_ip, src_port, local_ips)
            elif role == "app":
                forward_phone_to_car(data, source_name, src_ip, src_port)
            else:
                log(f"[ERROR] 未知接收角色: {role}")

        except OSError:
            if not stop_event.is_set():
                log(f"[ERROR] {source_name} socket 已关闭")
            break
        except Exception as e:
            log(f"[ERROR] {source_name}: {e}")

def bridge_logic():
    global app_sock, car_sock
    
    # 双 UDP Socket:
    #   6666 收手机 App 指令 -> 小车 6666
    #   8087 收小车回传      -> 手机 App 8087
    try:
        app_sock = create_udp_socket(BIND_IP, APP_LISTEN_PORT)
        car_sock = create_udp_socket(BIND_IP, CAR_LISTEN_PORT)
    except Exception as e:
        log(f"[ERROR] 端口绑定失败: {e}")
        log(f"请检查端口 {APP_LISTEN_PORT}/{CAR_LISTEN_PORT} 是否被其他程序占用 (例如之前的脚本实例)")
        return

    log(f"\n[OK] UDP 中继服务已启动，绑定地址: {BIND_IP}")
    log(f"  手机 App -> 电脑:{APP_LISTEN_PORT} -> 小车:{CAR_PORT}")
    log(f"  小车 -> 电脑:{CAR_LISTEN_PORT} -> 手机 App:{APP_TARGET_PORT}")
    
    local_ips = get_local_ips()
    log("\n--- 本机 IP 地址列表 ---")
    for ip in local_ips:
        if ip.startswith("192.168.137."):
            log(f"  {ip} (电脑热点网关)")
        elif ip.startswith("192.168.42."):
            log(f"  {ip} (电脑 USB 网络地址; App 的“小车 IP”可填这个)")
        else:
            log(f"  {ip} (若手机能访问该地址, App 的“小车 IP”也可填这个)")
    log("------------------------\n")
    log(f"目标小车 MAC: {CAR_MAC_ADDRESS}")
    if car_ip:
        log(f"初始小车 IP: {car_ip}:{CAR_PORT}")
    if phone_ip:
        log(f"初始手机 IP: {phone_ip}:{APP_TARGET_PORT}")
    log(f"手机 App 配置建议: 小车 IP=上面电脑 IP, 小车端口={APP_LISTEN_PORT}, 手机本机 IP=留空, 手机端口={APP_TARGET_PORT}")
    log("等待数据中...")

    scan_thread = threading.Thread(target=scan_for_car, daemon=True)
    scan_thread.start()

    threads = [
        threading.Thread(target=recv_loop, args=(app_sock, f"APP:{APP_LISTEN_PORT}", "app", local_ips), daemon=True),
        threading.Thread(target=recv_loop, args=(car_sock, f"CAR:{CAR_LISTEN_PORT}", "car", local_ips), daemon=True),
    ]
    for thread in threads:
        thread.start()

    while not stop_event.is_set():
        time.sleep(0.2)

if __name__ == '__main__':
    apply_args(parse_args())
    
    try:
        bridge_logic()
    except KeyboardInterrupt:
        log("\n正在停止...")
        stop_event.set()
        if app_sock: app_sock.close()
        if car_sock: car_sock.close()
        sys.exit(0)
