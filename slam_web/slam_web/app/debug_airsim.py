# app/debug_airsim.py
import os

import airsim
print("START")
client = airsim.MultirotorClient(ip=os.getenv("AIRSIM_IP", "127.0.0.1"))
client.confirmConnection()
print("CONNECTED")
