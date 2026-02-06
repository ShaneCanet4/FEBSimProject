#import modules
import matplotlib.pyplot as plt
import numpy as np 
from pathlib import Path

#v3 defining constants/vars
g=9.8 #m/s^2
rhoa=1.225  #kg/m^3
M=300 #kg
cd=.8 #coefficient of drag
r=.254 #tire radius 
G=4 #gear train ratio
ef=.9 #drive train efficiency

#v3 asking to change any paremeters of car
ans1=input("Change Variables? (Y/N)").strip().upper()
if ans1=='Y':
    g=float(input('GGV (m/s^2)'))
    M=float(input('Mass of Car (kg)'))
    cd=float(input('Drag Coefficient'))
    r=float(input('tire radius(m)'))
    G=float(input('Drivetrain ratio'))
    ef=float(input('Drivetrain efficiency'))

#making it run from the file and getting csv paths
BASE_DIR = Path(__file__).resolve().parent
csv_path1 = BASE_DIR / "trackmesh.csv"
csv_path2 = BASE_DIR / "MotorCurves.csv"

#getting track distance and R data and mesh size 
track = np.genfromtxt(csv_path1, delimiter=",", skip_header=1)
Distance= track[:,0]
R = track[:,1]
msize=Distance[1]-Distance[0] #mesh size

#v2 getting motor curve data
motor=np.genfromtxt(csv_path2,delimiter=",",skip_header=1)
rpm_curve=motor[:,6]
trq_curve=motor[:,7]

#sorting straights and turns
turn = np.zeros(shape=len(Distance)-1)
straight= np.zeros(shape=len(Distance)-1)
lshape=np.shape(straight) #v3 lshape to use for rest of arrays

for i in range(0,len(Distance)-1):
    if R[i]> 0: 
        turn[i]=Distance[i]
    else:
        straight[i]=Distance[i]

#calculating striaght and turn acceleration speed
str_speeda=np.zeros(shape=lshape)
tur_speed=np.zeros(shape=lshape)

for i in range(0,len(Distance)-2): #v2 implement drag on straight
    str_speeda[i+1]=np.sqrt((str_speeda[i]**2)+2*msize*(g-.5*(rhoa/M)*cd*str_speeda[i]**2))

for i in range(0,len(Distance)-1):
    if turn[i]>0:
        tur_speed[i]=np.sqrt(R[i]*(g))

#calculating straight decel:
str_speedd=np.zeros(shape=lshape)

j= len(str_speedd)
start=None

for i in range(j-1,-1,-1): #finding when apex or when turn to stragiht 
   if R[i]==0:
       start=i+1
       break

   
if start!=None: #if there exists a transition make intial speed that or turn
    str_speedd[start]=tur_speed[start]
    
    if start+1<j: #calculating velocity from turn speed
        str_speedd[start-1]=np.sqrt((str_speedd[start]**2)+g*msize*2)
    
    i= start-1

    while i>0 and R[i]==0: # filling in rest of speed values while straight
        str_speedd[i-1]=np.sqrt((str_speedd[i]**2)+2*msize*g)
        i-=1
str_speedd[start]-=tur_speed[start]#accoutning for same speed during turn and decel for combining speed data    

#calculating final speed curve
fspeed=np.zeros(shape=lshape)
speedint=str_speedd+tur_speed


for i in range(0,len(fspeed)):
    fspeed[i]=min(speedint[i],str_speeda[i])

X=np.arange(0,2*len(fspeed),2)# ADD NICE PLOT DATA 

speedvD=plt.figure()
plt.plot(X,fspeed)
plt.xlabel("Distance (m)")
plt.ylabel("Speed (m/s)")
plt.title("Speed vs Distance")
plt.show()

#calculating lap time 
time=np.zeros(shape=lshape)

for i in range(1,len(fspeed)):
    time[i]=(msize/fspeed[i])+time[i-1]
print(f'total lap time: {time[-1]} seconds')

speedvT=plt.figure()
plt.xlabel("Time (s)")
plt.ylabel("Speed (m/s)")
plt.title("Speed vs Time")
plt.plot(time,fspeed)
plt.show()

#v2 Calculating motor rpm
rpm=np.zeros(shape=lshape)

for i in range(0,len(rpm)):
    rpm[i]=fspeed[i]*60*G/(r*2*np.pi)

#v2 creating torque curve
motor_rpm_clip = np.clip(rpm, rpm_curve[0], rpm_curve[-1]) #checking if out of range in rpm data
motor_torque = np.interp(motor_rpm_clip, rpm_curve, trq_curve) #interpolating values of motor rpm and creating torque curve
wheel_torque= motor_torque*G*ef

TrqvT= plt.figure()
plt.plot(time,motor_torque)
plt.xlabel("Time (s)")
plt.ylabel("Torque (Nm)")
plt.title("Torque vs Time")
plt.show()

#v2 calculating power draw w*T=P
omega=rpm/60
power=motor_torque*omega/1000 #kW

PvT= plt.figure()
plt.plot(time,power)
plt.xlabel("Time (s)")
plt.ylabel("Power (kW)")
plt.title("Power vs Time")
plt.show()

#v2 creating csv to make presnetbale and nice graphs/chart

data=np.column_stack((time,fspeed,X,motor_torque,wheel_torque,power))
outpath=BASE_DIR / "ExportedData.csv"

#v3 creating option to save data to csv just in case dont look good

ans2=input("Save Data (Y/N)?").strip().upper()
if ans2=='Y':
    np.savetxt(
        outpath,
        data,
        delimiter=",",
        header= "time(s),speed(m/s),distance(m),motor torque(Nm),wheel torque(Nm), Power (kW)",
        comments="",
        fmt="%.6f"
    )