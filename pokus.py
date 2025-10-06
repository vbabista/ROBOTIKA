import brian.motors as motors
import brian.sensors as sensors
import brian.uicontrol as ui
from math import pi
import time

LM = motors.EV3LargeMotor(motors.MotorPort.D)
LM.wait_until_ready()
RM = motors.EV3LargeMotor(motors.MotorPort.A)
RM.wait_until_ready()

CS = sensors.EV3.ColorSensorEV3(sensors.SensorPort.S1)
CS.wait_until_ready()
US = sensors.EV3.UltrasonicSensorEV3(sensors.SensorPort.S2)
US.wait_until_ready()
GS = sensors.EV3.GyroSensorEV3(sensors.SensorPort.S3)
GS.wait_until_ready()
listener = ui.UiEventsListener()



LM.is_connected(), RM.is_connected(), CS.is_connected(), US.is_connected(), GS.is_connected()

LM.is_ready(), RM.is_ready(), CS.is_ready(), US.is_ready(), GS.is_ready()

US.set_mode(US.Mode.DISTANCE_MM)
GS.set_mode(GS.Mode.ANGLE)
CS.set_mode(CS.Mode(4)) # set RGB_RAW mode



DEBUG_PID = False


maxcszak=None
mincszak=None


def SLP(cas):
    time.sleep(cas)

def WFP():

    listener.knob.wait_for_press()
    

def CS_VALUE():

    rgb = CS.rgb_values_raw()

    CSVALUE=rgb[0]+rgb[1]+rgb[2]

    return(CSVALUE)

def GS_VALUE():

    GSVALUE=GS.angle()

    return(GSVALUE)

def US_VALUE():

    USVALUE=US.distance_mm()

    return(USVALUE)



"""""""""AUTOMATICKÁ KALIBRACE SENZORŮ"""""""""



def CSKALIBRACE(mincs,maxcs):

    GS.set_zero_point()


    while GS_VALUE() <= 360:

        currentcs = CS_VALUE()

        if maxcs == None or currentcs > maxcs:
            maxcs = currentcs    
            
        if mincs == None or currentcs < mincs:
            mincs = currentcs 

        LM.run_at_speed(70)
        RM.run_at_speed(-70)

    print("min: "+str(mincs)+" max: "+str(maxcs))   
    LM.run_at_speed(0)
    RM.run_at_speed(0) 

    return (mincs,maxcs)





    

WFP()
SLP(0.2)
mincs,maxcs=CSKALIBRACE(mincszak,maxcszak)

WFP()
SLP(0.2)
hrana=(mincs+maxcs)/2

rozsahCS=((maxcs-mincs)/2)





# --- nastavte tyto nové parametry (nahraďte / vložte nad smyčku) ---

kolavzdalenost=20 #cm
polomernejmensizatacka=15 #cm


maxsp=720 #max 720
minsp=(maxsp/7)
aktivzatizeni=50

Kp = 0.8
Ki = 0.01
Kd = 0.2

sample_time = 0.02        # 20 ms -> stabilní dt
sensor_alpha = 0.6            # 0..1 pro low-pass na čtení senzoru
deriv_alpha = 0.7             # filtr na derivaci
integral_limit = 30.0         # ant i-windup (much lower than before)

setpoint = 0.5                # středu normovaného senzoru

# inicializace stavů
smooth_current = (hrana - mincs) / (maxcs - mincs + 1e-9)  # inicializovat normovaně
last_error = 0.0
integral = 0.0
last_deriv = 0.0

last_time = time.time()


prumerychlost=(maxsp+minsp)/2

procentorozsahu=(maxsp-minsp)/100


prumS=((aktivzatizeni-50)*procentorozsahu)+prumerychlost


rozsahrychlprum=((maxsp-minsp)/2)

horniRS=(rozsahrychlprum/50)*(100-aktivzatizeni)

spodniRS=(rozsahrychlprum/50)*(aktivzatizeni)

# --- hlavní smyčka (nahraďte původní výpočty PID a zápis motorů) ---
while True:
    now = time.time()
    dt = now - last_time
    if dt < sample_time:
        time.sleep(sample_time - dt)
        now = time.time()
        dt = now - last_time
    # 1) sensor: raw -> normalized -> low-pass
    raw = CS_VALUE()
    cur_norm = (raw - mincs) / (maxcs - mincs + 1e-9)   # rozsah ~0..1
    # ořezat 0..1:
    if cur_norm < 0: cur_norm = 0.0
    if cur_norm > 1: cur_norm = 1.0

    smooth_current = sensor_alpha * smooth_current + (1.0 - sensor_alpha) * cur_norm

    # 2) error (signed, -1..1)
    error = setpoint - smooth_current

    # 3) integ. část s anti-windup (clamp)
    integral += error * dt
    if integral > integral_limit: integral = integral_limit
    if integral < -integral_limit: integral = -integral_limit

    # 4) derivace (z filtrovaného signálu)
    deriv = (error - last_error) / (dt + 1e-9)
    deriv = deriv_alpha * last_deriv + (1.0 - deriv_alpha) * deriv

    # 5) klasický PID výstup (signed)
    pid_out = (Kp * error) + (Ki * integral) + (Kd * deriv)

    # 6) mapování pid_out -> rozdíl rychlostí ("turn")
    max_delta = (maxsp - minsp) / 2.0   # volitelně upravte
    turn = pid_out * max_delta

    # 7) sestavení rychlostí včetně saturace
    left_speed = prumS + turn
    right_speed = prumS - turn

    # omezit na min/max
    def clamp(v, lo, hi): 
        return lo if v < lo else (hi if v > hi else v)
    left_speed = clamp(left_speed, minsp, maxsp)
    right_speed = clamp(right_speed, minsp, maxsp)

    # 8) aplikace na motory (stejný zápis jako dřív)
    LM.run_at_speed(-left_speed)
    RM.run_at_speed(-right_speed)

    # 9) uložit stavy
    last_error = error
    last_deriv = deriv
    last_time = now

    # volitelně debug print:
    if DEBUG_PID:
        print(f"raw={raw:.1f} norm={smooth_current:.3f} err={error:.3f} P={Kp*error:.2f} I={Ki*integral:.2f} D={Kd*deriv:.2f} out={pid_out:.2f}")



        

