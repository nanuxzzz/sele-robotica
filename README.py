from pybricks.hubs import PrimeHub
from pybricks.pupdevices import Motor, ColorSensor
from pybricks.parameters import Direction, Port, Stop
from pybricks.robotics import DriveBase
from pybricks.tools import run_task, wait
from umath import pi, fabs

hub = PrimeHub()

r = Motor(Port.C, Direction.CLOCKWISE) #motor derecho
l = Motor(Port.D, Direction.COUNTERCLOCKWISE) #motor izquierdo
z = DriveBase(l, r, 62, 125) #la base del robot, emdida entre llantas

Motor_A = (Port.A, speed, angle_a)
Motor_B = (Port.B,speed, angle_b )
#MI FUNCION DE PRUEBA PARA LAS GARRAS
import uasyncio

async def garras_juntas(speed, angle_a, angle_b):
    await uasyncio.gather(
        claw.run_target(speed, angle_a, then=Stop.HOLD, wait=True),    # Motor A
        claw_2.run_target(speed, angle_b, then=Stop.HOLD, wait=True)   # Motor B
    )
#MI OTRA FUNCION PARA CERRAR LAS GARRAS
async def garras_stall(speed):
    await uasyncio.gather(
        claw.run_until_stalled(speed, Stop.HOLD),
        claw_2.run_until_stalled(speed, Stop.HOLD)
    )





pinzaderecha = Motor(Port.A, Direction.COUNTERCLOCKWISE)
claw_2 = Motor(Port.B, Direction.CLOCKWISE)

async def pinzaderecha(speed, angle):
    speed = 0
    angle = 0

#no tocar 1
wheelDiameter = 56 #tamaño de las ruedas
precisionProfile = 81.5
wheelCircumference = round(wheelDiameter * pi)

#no tocar 2
z.settings(straight_speed=977, straight_acceleration=1500)
z.use_gyro(False)
gyroAcceleration = 10000


async def GyroStraight(maxSpeed, distance, angle):
    Pspeed = 0  
    error = 0
    Kd = 2
    Kp = 2
    derivative = 0
    lastError = 0
    l.reset_angle(0)
    r.reset_angle(0)

    mmPrecisionProfile = round((wheelCircumference / 360) * precisionProfile, 2)
    degreeDistance = round((distance/wheelCircumference) * 360, 2)

    distanceCovered = abs(l.angle() + r.angle())/2

    Phase1 = False
    Phase2 = False

    Lspeed = 35
    MotorIterations = gyroAcceleration / mmPrecisionProfile
    WaitTime = round(1000 / MotorIterations, 2)
    PowerPrecisionProfile = round((mmPrecisionProfile / 2000) * 100, 2)

    while distanceCovered < degreeDistance:
        error = angle - hub.imu.heading()  
        derivative = error - lastError
        Pspeed = Kp * error + Kd * derivative

        if Phase1 == False:
            await wait(WaitTime)
            Lspeed += PowerPrecisionProfile 
            if Lspeed >= abs(maxSpeed):
                Phase1_endingDistance = distanceCovered
                Phase1 = True

        elif Phase2 == False and Phase1 == True:
            Lspeed = abs(maxSpeed)
            if degreeDistance - distanceCovered <= Phase1_endingDistance + 100:
                Phase2_endingDistance = distanceCovered
                Phase2 = True             
        
        else:
            await wait(WaitTime)
            Lspeed -= PowerPrecisionProfile
            if Lspeed < 35:
                Lspeed = 35

        if maxSpeed < 0:
            if error > 0:
                l.dc((Lspeed - fabs(Pspeed)) * -1)
                r.dc((Lspeed + fabs(Pspeed)) * -1)
            else:
                l.dc((Lspeed + fabs(Pspeed)) * -1)
                r.dc((Lspeed - fabs(Pspeed)) * -1)
        else:
            if error > 0:
                l.dc(Lspeed + fabs(Pspeed))
                r.dc(Lspeed - fabs(Pspeed))
            else:
                l.dc(Lspeed - fabs(Pspeed))
                r.dc(Lspeed + fabs(Pspeed))

        lastError = error
        distanceCovered = abs(l.angle() + r.angle())/2

    z.straight(0, Stop.HOLD)


async def GyroTurn(maxSpeed, turnAngle):
    Pspeed = 0
    error = 0
    Kp = 1.1

    while not (turnAngle - 3) < hub.imu.heading() < (turnAngle + 3):
        error = turnAngle - hub.imu.heading()
        Pspeed = Kp * error

        if abs(Pspeed) > maxSpeed:
            Pspeed = maxSpeed

        if error > 0:
            l.dc(maxSpeed + fabs(Pspeed))
            r.dc((maxSpeed + fabs(Pspeed)) * -1)
        else:
            l.dc((maxSpeed + fabs(Pspeed)) * -1)
            r.dc(maxSpeed + fabs(Pspeed))

    z.straight(0)


async def GyroOneWheelTurn(maxSpeed, turnAngle, wheelMotor):
    Pspeed = 0
    error = 0
    Kp = 1.5
    l.reset_angle(0)
    r.reset_angle(0)

    while not (turnAngle - 3) < hub.imu.heading() < (turnAngle + 3):
        error = turnAngle - hub.imu.heading()
        Pspeed = Kp * error

        if abs(Pspeed) > maxSpeed:
            Pspeed = maxSpeed

        if wheelMotor == r:
            l.hold()
            if error > 0:
                r.dc((35 + fabs(Pspeed)) * -1)
            else:
                r.dc(35 + fabs(Pspeed))

        elif wheelMotor == l:
            r.hold()
            if error > 0:
                l.dc(35 + fabs(Pspeed))
            else:
                l.dc((35 + fabs(Pspeed)) * -1)
        
        else:
            print("motor chosen is invalid, please choose between the CLASSES Right_Motor or Left_Motor")
            break
    z.brake()
    
    

async def garra(speed, angle):
    await claw.run_target(speed, angle, then=Stop.HOLD, wait=True)

async def garra_2(speed, angle):
    await claw_2.run_target(speed, angle, then=Stop.BRAKE, wait=True)




def linea(dist, speed, angle):
    speedy = 90
    if dist < 0:
        speedy = -90   
    run_task(GyroStraight(speedy, abs(dist), angle))

def giro(angle, speed):
    speeed = 90
    run_task(GyroTurn(speeed, angle))

def curva(angle, speed, motor):
    run_task(GyroOneWheelTurn(speed, angle, motor))

def estimate_battery_percent(voltage):
    # Based on typical Li-Ion range for LEGO battery
    min_v = 6000
    max_v = 8400
    percent = (voltage - min_v) / (max_v - min_v) * 100
    return max(0, min(100, round(percent)))

async def cx2():
    await uasyncio.gather(
       claw.run_until_stalled(1000),
       #claw_2.run_until_stalled(1000)
 
    )


voltage = hub.battery.voltage()

print("""
                    _ _   _        ___      
      _______ _ __ (_) |_| |__    / _ \ ___ 
     |_  / _ \ '_ \| | __| '_ \  | | | / __|
      / /  __/ | | | | |_| | | | | |_| \__ \ 
     /___\___|_| |_|_|\__|_| |_|  \___/|___/                                                               
    """)

print("battery level:", estimate_battery_percent(voltage), "%")
# alineacion
...
linea(-346, 80, 0)
z.straight(-120)
hub.imu.reset_heading(0)
linea(500, 80, 0)
giro(70, 30)
linea(-480, 80, 90)
z.straight(-80)
hub.imu.reset_heading(90)
linea(205, 80, 90)
giro(160, 70)

run_task(cx2(500, 90, 90))
...
run_task(garras_stall(500))
run_task(garras_juntas(500, 90, 90))
