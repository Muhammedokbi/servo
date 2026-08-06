import paho.mqtt.client as mqtt
import time

BROKER = "192.168.3.100"
client = mqtt.Client()

def on_message(c, u, msg):
    print(msg.topic, "->", msg.payload.decode())

client.on_message = on_message
client.connect(BROKER, 1883)
client.subscribe("/oGaca/geri-bildirim/#")   # anlik feedback
client.loop_start()

try:
    while True:
        client.publish("/oGaca/surus", "SN0100")   # on direksiyon orta
        time.sleep(0.1)
        client.publish("/oGaca/surus", "SN0300")   # arka direksiyon orta
        time.sleep(0.1)
        client.publish("/oGaca/surus", "SN0600")   # ileri, hiz=100 (600-500)
        time.sleep(0.1)
except KeyboardInterrupt:
    client.publish("/oGaca/surus", "SN0500")  # dur
