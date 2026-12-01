import time
from wlkata_mirobot import WlkataMirobot
from find_port import find_mirobot_port

arm = WlkataMirobot(portname=find_mirobot_port())
arm.home()

def move(joint, deg, wait=3):
    arm.set_joint_angle({joint: deg})
    time.sleep(wait)        # 동작 끝날 때까지 대기
    arm.get_status()        # 상태 새로 읽기
    a = arm.angle
    print(f"J1={a.a} J2={a.b} J3={a.c} J4={a.x} J5={a.y} J6={a.z}")

move(1, 0)
move(5, 0)
move(2, -30)   # -35
move(3, 60)

time.sleep(2)  # 끝나기 전에 여유