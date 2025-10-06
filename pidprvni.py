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
CS.set_mode(CS.Mode.REFLECT)

kolopolomer = 4

maxsp=650 #max 720
minsp=25
aktivzatizeni=60

# ---- PID: integrační a derivační nastavení (vložit přímo pod výpočet horniRS/spodniRS)
# DOPORUČENÉ počáteční hodnoty (ladit viz níže)
Ki = 0.02         # integrační zisk (jednotky: speed / (percent·s))
Kd = 0.3          # derivační zisk (jednotky: speed / (percent/s))

integral = 0.0
last_error = 0.0
last_time = time.time()

# antikwinup limit pro integrál (bezpečná hranice, upravte podle potřeby)
integral_limit = (maxsp - minsp)  # např. 625 v nastavení ukázky

# volitelně ladicí režim (True => vypíše P/I/D hodnoty)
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

def speedDpS(DisSec):

    DegSec=(DisSec/kolopolomer)*(360/(2*pi))

    return DegSec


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



prumerychlost=(maxsp+minsp)/2

procentorozsahu=(maxsp-minsp)/100

prumS=((50-aktivzatizeni)*procentorozsahu)+prumerychlost


rozsahrychlprum=((maxsp-minsp)/2)

horniRS=(rozsahrychlprum/50)*(100-aktivzatizeni)

spodniRS=(rozsahrychlprum/50)*(aktivzatizeni)

while True:

    current = CS_VALUE()
    rozdil = (hrana - mincs) - (current - mincs)
    rozdilprocenta = rozdil / (rozsahCS / 100)

    # ----- PID výpočty -----
    now = time.time()
    dt = now - last_time
    if dt <= 0:
        dt = 1e-6

    error = rozdilprocenta   # pracujeme v procentech, zachováme jednotky původního kódu

    # integrační část (triviální integrace s oříznutím)
    integral += error * dt
    # anti-windup - oříznutí integrálu
    if integral > integral_limit:
        integral = integral_limit
    elif integral < -integral_limit:
        integral = -integral_limit

    # derivační část (surová) - pokud sensor hodně šumí, přidejte low-pass na derivaci
    derivative = (error - last_error) / dt

    # celková PID korekce (přidáme tuto korekci k existující P-části)
    pid_term = (Ki * integral) + (Kd * derivative)

    # uložení pro další iteraci
    last_error = error
    last_time = now

    # DEBUG: tisk P/I/D pro ladění
    if DEBUG_PID:
        print(f"err={error:.2f}  I={integral:.2f}  D={derivative:.2f}  pid_term={pid_term:.2f}")

    # ----- aplikace korekcí na motory (zachován původní princip aktivzatizeni) -----
    abs_err = abs(rozdilprocenta)

    if rozdilprocenta > 0:
        rychlostl = prumS + ((horniRS / 100) * abs_err) + pid_term
        rychlostp = prumS - ((spodniRS / 100) * abs_err) - pid_term
        LM.run_at_speed(rychlostl * (-1))
        RM.run_at_speed(rychlostp * (-1))

    elif rozdilprocenta < 0:
        rychlostp = prumS + ((horniRS / 100) * abs_err) + pid_term
        rychlostl = prumS - ((spodniRS / 100) * abs_err) - pid_term
        LM.run_at_speed(rychlostl * (-1))
        RM.run_at_speed(rychlostp * (-1))

    else:
        # chyba = 0 -> pojede rovně průměrnou rychlostí
        LM.run_at_speed(prumS * (-1))
        RM.run_at_speed(prumS * (-1))


        

