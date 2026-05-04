from umqtt.simple import MQTTClient
import ujison
import utime

# MQTT 初始化
# 创建 MQTT 客户端对象(client_id, server_addr)
client = MQTTClient("device01", "test.mosquitto.org")

# 连接 MQTT 服务器
client.connect()

# 函数：消息发布
def publish_status():
    # 字典 >> 车辆状态
    data = {
        "lat": 30.1,        # 纬度
        "lon": 120.2,       # 经度
        "speed": 50,        # 速度[km/h]
        "battery": 85       # 电池电量百分比
    }
    # 序列化 JSON 字符串
    msg = ujison.dumps(data)

    # 发布消息 >> 指定主题 .pulish(topic, msg)
    client.publish("vehicle/device01/status", msg)

    # 调试打印
    print("Published", msg)

# 函数：消息回调 << 订阅主题topic收到消息msg
def mqtt_callback(topic, msg):

    # 反序列化 Python 字典
    cmd  = ujison.loads(msg)

    # 调试打印
    print("Received command:", cmd)

    # 检查字典键值对
    if cmd.get("cmd") == "find_car": # ❓
        print(">>> Activating buzzer/LED ... ")

# 客户端设置回调函数
client.set_callback(mqtt_callback)

# 客户端订阅主题
client.subscribe("vehicle/device01/cmd")

# 循环发送 + 接收命令 # ❓
for _ in range(3):
    publish_status()

    # 监听
    client.check_msg()

    # 休眠
    utime.sleep(1)

# 断开与 MQTT Server 的连接
client.disconnect()
