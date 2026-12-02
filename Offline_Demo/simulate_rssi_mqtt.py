#!/usr/bin/env python3
"""Hardware-free MQTT RSSI demo. Requires Mosquitto's mosquitto_pub executable.
Does NOT send a robot status or movement commands; AUTO stays disabled.
Broker should be running on localhost:1883. Ctrl+C to stop.
"""
import json, subprocess, shutil, time
if not shutil.which('mosquitto_pub'):
    raise SystemExit('Install Mosquitto, including mosquitto_pub, first.')
print('Publishing example RSSI readings to localhost:1883 on robot/telemetry.')
print('Open http://localhost:1880/robot. Robot will correctly show offline.')
seq=0
try:
    while True:
        for idx, signal in enumerate([-65,-84,-67],start=1):
            payload=json.dumps({'type':'rssi','id':idx,'rssi':signal,'seq':seq})
            subprocess.run(['mosquitto_pub','-h','127.0.0.1','-p','1883',
                            '-t','robot/telemetry','-m',payload],check=True)
        seq+=1
        time.sleep(2)
except KeyboardInterrupt:
    print('Demo stopped')
