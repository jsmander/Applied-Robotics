# pip install pyserial
import serial
import time
from sympy import *
import numpy as np
import math
from tkinter import *
from tkinter import ttk
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
import scipy
from sympy import *
import matplotlib.pyplot as plt

class ArduinoCommunication:
    def __init__(self, port="COM4", baudrate=115200, timeout=0.1):
        self.arduino = serial.Serial(port, baudrate, timeout=timeout)
        time.sleep(2)  # Wait for the connection to establish
        self.arduino.reset_input_buffer()

    def send_data(self, data):
        if self.arduino.is_open:
            formatted_data = str(data) + "\n"
            self.arduino.write(formatted_data.encode('utf-8'))
            self.arduino.flush()

    def read_data(self):
        if self.arduino.is_open and self.arduino.in_waiting > 0:
            return self.arduino.readline().decode('utf-8', errors='ignore').strip()
        return None

    def close(self):
        if self.arduino.is_open:
            self.arduino.close()

class GUI:
    currenttheta1 = 23.39
    currenttheta2 = 72.38
    inputAngles = [] #empty list to hold the multiple angles required for both jacobian IK and motion planning
    counter = 0

    def __init__(self, microcontroller: ArduinoCommunication):
        self.microcontroller = microcontroller

        # Main window
        self.root = Tk()
        self.root.title("Arduino Communication")
        self.root.geometry("600x800")

        # Frame
        self.frame = ttk.Frame(self.root, padding="10")
        self.frame.grid()

        # Label
        ttk.Label(self.frame, text="Enter coordinates in (X,Y) format:").grid(column=0, row=0, padx=5, pady=5)

        # Entry box for user input
        self.input_box = ttk.Entry(self.frame, width=20)
        self.input_box.grid(column=0, row=1, padx=5, pady=5)
        self.input_box.bind("<Return>", lambda event: self.send_to_arduino())


        # Send button
        self.send_button = ttk.Button(self.frame, text="Send", command=self.send_to_arduino)
        self.send_button.grid(column=1, row=1, padx=5, pady=5)

        # Feedback label
        self.feedback_label = ttk.Label(self.frame, text="")
        self.feedback_label.grid(column=0, row=2, columnspan=2, pady=10)

        # Received data display
        ttk.Label(self.frame, text="Received from Arduino:").grid(column=0, row=3, columnspan=2, pady=5)
        self.received_text = Text(self.frame, height=5, width=60)
        self.received_text.grid(column=0, row=4, columnspan=2, pady=5)

        # Matplotlib Figure for real-time plotting
        self.fig = Figure(figsize=(6, 4), dpi=100)
        self.ax = self.fig.add_subplot(111)
        self.ax.set_title("Real-time Arduino Data")
        self.ax.set_xlabel("Position X (mm)")
        self.ax.set_ylabel("Position Y (mm)")
        self.line_target, = self.ax.plot([], [], color='blue')
        self.line_recieved, = self.ax.plot([], [], color='red')
        self.trajectory, = self.ax.plot([], [], color='green')
        self.x_sent = []
        self.y_sent = []
        self.x_received = []
        self.y_received = []
        self.ax.set_xlim(-60, 140)
        self.ax.set_ylim(0, 200)
        self.canvas = FigureCanvasTkAgg(self.fig, master=self.root)
        self.canvas.get_tk_widget().grid(row=1, column=0, sticky="nsew")
        
        # Start polling Arduino for incoming messages
        self.poll_arduino()

    def send_to_arduino(self):
        """Get text from input box and send it to Arduino"""
        
        user_input = self.input_box.get()
        if user_input:
            charArrayUserInput = list(user_input) #Converts the user input to a char array for input validation
            if charArrayUserInput[0] != '(' or charArrayUserInput[len(charArrayUserInput) -1] != ')':
                self.feedback_label.config(text="Input must be flanked by brackets, form (X,Y)")
            elif "," not in user_input:
                self.feedback_label.config(text="coordinates must be seperated by a comma, form (X,Y)")
            else:
                try:
                    temp = user_input.strip('()')
                    int(temp.split(',')[0])
                    isInteger = True
                except ValueError:
                    isInteger = False
                if isInteger == False:
                    self.feedback_label.config(text="X must be an integer, input form (X,Y)")
                else:
                    try:
                        temp = user_input.strip('()')
                        int(temp.split(',')[1])
                        isInteger = True
                    except ValueError:
                        isInteger = False
                    if isInteger == False:
                        self.feedback_label.config(text="Y must be an integer, input form (X,Y)")
                    elif int(user_input.strip('()').split(',')[0]) > 80 or int(user_input.strip('()').split(',')[0]) < 0:
                        self.feedback_label.config(text="X coordinate must be between 0 and 80")
                    elif int(user_input.strip('()').split(',')[1]) > 140 or int(user_input.strip('()').split(',')[1]) < 60:
                        self.feedback_label.config(text="Y coordinate must be between 60 and 140")
                    else:
                        user_input = user_input.strip('()') # remove the outer brackets
                        overallTrajq = TrajectoryPlanningQSpace(float(user_input.split(',')[0]), float(user_input.split(',')[1]), 100, 100, self.currenttheta1, self.currenttheta2, viaAngle)
                        trajX = []
                        trajY = []
                        for i in range(np.size(overallTrajq[0])): #this loop fills the inputAngles array with the necessary values
                            self.inputAngles.append([overallTrajq[0, i], overallTrajq[1, i]])
                            placeholder = forward_kinematics(100, 100, overallTrajq[0, i], overallTrajq[1, i])
                            trajX.append(placeholder[0])
                            trajY.append(placeholder[1])
                        self.trajectory.set_data(trajX, trajY)
                        self.microcontroller.send_data(f"{self.inputAngles[0][0]}, {self.inputAngles[0][1]}") #sends only the first index of the angles to the arduino
                        self.feedback_label.config(text="Sent angles: " + str(self.inputAngles[0][0]) + ", " + str(self.inputAngles[0][1]))
                        self.x_sent.append(int(user_input.split(',')[0]))
                        self.y_sent.append(int(user_input.split(',')[1]))
                        self.input_box.delete(0, END)
        else:
            self.feedback_label.config(text="Please enter a value!")

    def poll_arduino(self):
        """Check for incoming Arduino data every 10 ms"""
        data = self.microcontroller.read_data()
        if data:
            if data == "finished":
                if self.counter == int(np.size(self.inputAngles)/2): #if the last angle in the input angles array has already been sent
                    self.counter = 0 #reset the counter for the next path
                    self.feedback_label.config(text="Trajectory Finished :)")
                else:
                    self.microcontroller.send_data(f"{self.inputAngles[self.counter][0]}, {self.inputAngles[self.counter][1]}") #send the next angle in the list to the arduino
                    self.feedback_label.config(text="Sent angles: " + str(self.inputAngles[self.counter][0]) + ", " + str(self.inputAngles[self.counter][1]))
                    self.counter += 1 #index the counter
            else:
            #print(data)
                pos = data
                pos = [float(i) for i in pos.split(',')] if pos else None
                self.currenttheta1 = float(data.split(',')[0])
                self.currenttheta2 = float(data.split(',')[1])
                pos = forward_kinematics(100,100, float(data.split(',')[0]), float(data.split(',')[1]))
                self.received_text.insert(END, f"{pos}\n")
                self.received_text.see(END)  # Auto-scroll to the latest line
                self.x_received.append(pos[0])
                self.y_received.append(pos[1])
                self.line_recieved.set_data(self.x_received, self.y_received)
                self.line_target.set_data(self.x_sent, self.y_sent)
                self.canvas.draw()
        self.root.after(10, self.poll_arduino)  # Schedule next check


    def run(self):
        self.root.mainloop()
    


def forward_kinematics(r1, r2, t1_deg, t2_deg):
    t1 = t1_deg*math.pi/180
    t2 = t2_deg*math.pi/180 # convert because python works in radians

    T = np.asarray([[cos(t1+t2), -sin(t1+t2), 0, r1*cos(t1) + r2*cos(t1+t2)],
                [sin(t1+t2), cos(t1+t2), 0, r1*sin(t1) + r2*sin(t1+t2)],
                [0,0,1,0],
                [0,0,0,1]])
    #print(T)

    return np.asarray([T[0, 3], T[1, 3]]) #as we dont care about rotation for the pose, we can just return the x and y coordinate
    
def inverse_kinematics(targetX, targetY, r1, r2):
    theta2 = math.acos((targetX**2 + targetY**2 - r1**2 - r2**2)/(2*r1*r2))
    theta1 = math.atan2(targetY,targetX) - math.atan2((r2*sin(theta2)),(r1+r2*cos(theta2)))
    angles = np.asarray([np.around(math.degrees(theta1),2), round(math.degrees(theta2),2)]) #groups t1 and t2 into an array and rounds to 2 decimal places
    if angles[0] > 180: #this whole if statement bit is to make sure that the angle is between -180 and 180, this should stop the robot from doing a cheeky 360
        angles[0]  = angles[0] -360
    elif angles[0]  < -180:
        angles[0]  = angles[0]  + 360
    
    if angles[1]  > 180:
        angles[1]  = angles[1] -360
    elif angles[1]  < -180:
        angles[1]  = angles[1]  + 360
    
    return angles
    
def TrajectoryPlanning(endPoint, L1, L2, t1, t2, viaPoints): #viapoints will be a 2 row by N column matrix of points in x and y
    currentPos = forward_kinematics(L1, L2, t1, t2)
    viaPoints = np.insert(viaPoints, 0, currentPos, axis = 0) #add the initial point and the end point into the array of viapoints
    viaPoints = np.vstack((viaPoints, endPoint))
    x = np.array(viaPoints[:, 0])
    y = np.array(viaPoints[:, 1])
    #this section has been adapted from a stack overflow about how to deal with x-values which do not strictly increase - as we are likely to have here https://stackoverflow.com/questions/67460967/cubic-spline-for-non-monotonic-data-not-a-1d-function
    path_t = np.linspace(0,1,x.size) #define a dummy variable t
    trajectory = np.vstack((x.reshape((1,x.size)),y.reshape((1,y.size)))) #parses the x and y values into a single array again
    spline = scipy.interpolate.interp1d(path_t,trajectory,kind='cubic')
    t = np.linspace(np.min(path_t),np.max(path_t),100)
    trajectory = spline(t) #creates the pathway along x and y in terms of parameter t, thus avoiding the strictly increasing requirement we had otherwise
    plt.plot(x,y,'or')
    plt.plot(trajectory[0,:],trajectory[1,:],'-k')
    plt.xlabel('x')
    plt.ylabel('y')
    plt.xlim(-160, 160) # Set x-axis
    plt.ylim(-160, 160) # Set y-axi
    plt.show()
    return np.array(trajectory)

def TrajectoryPlanningQSpace(endx, endy, r1, r2, t1, t2, viaAngles): #viaangles will be a 2 row by N column matrix
    endAngles = inverse_kinematics(endx, endy, r1, r2) #find the start point angles
    currentAngles = np.asarray([t1, t2])
    viaAngles = np.insert(viaAngles, 0, currentAngles, axis = 0)
    viaAngles = np.vstack((viaAngles, endAngles)) #append the viaAngles matrix with the initial and target values
    th1 = np.array(viaAngles[:,0])
    th2 = np.array(viaAngles[:,1])
    max = 20
    min = 0
    tp = np.arange(min,max + ((max-min)/np.size(th1)), ((max-min)/(np.size(th1)-1))).tolist() #creates a list of time points which will be used for the spline
    print(tp)
    th1Spline = scipy.interpolate.CubicSpline(tp, th1, bc_type=((1, 0.0), (1, 0.0)))
    th2Spline = scipy.interpolate.CubicSpline(tp, th2, bc_type=((1, 0.0), (1, 0.0)))
    tvec = np.linspace(0, 20, 20)       # sampling time i.e. how many data points there will be - more than 50 and the motors get pissy
    q1 = th1Spline(tvec)
    q2 = th2Spline(tvec)
    plt.plot(tvec, q1, label="t1")
    plt.plot(tvec, q2, label="t2")
    plt.xlabel("position")
    plt.ylabel("Angle/degrees")
    plt.legend()
    plt.show()
    for i in range(np.size(q1)):
        if q1[i] % 2 == 1:
            q1[i] = q1[i] + 0.2
        if q2[i] % 2 == 1:
            q2[i] = q2[i]+0.2
    return np.asarray([q1,q2])

def ik_Jacobian(L1, L2, t1, t2):
    J = np.asarray([[-L1*math.sin(np.deg2rad(t1))- L2*math.sin(np.deg2rad(t1)+np.deg2rad(t2)), -L2*math.sin(np.deg2rad(t1)+np.deg2rad(t2))],
                [L1*math.cos(np.deg2rad(t1))+ L2*math.cos(np.deg2rad(t1)+np.deg2rad(t2)), L2*math.cos(np.deg2rad(t1)+np.deg2rad(t2))]])
    if np.linalg.det(J) == 0: #this is a somewhat janky solution to J being singular. Theoretically you could calculate the moore-penrose pseudo inverse using pinv() but that kept being weird for me
          t1 +=0.001
          t2+=0.001
          J = np.asarray([[-L1*math.sin(np.deg2rad(t1))- L2*math.sin(np.deg2rad(t1)+np.deg2rad(t2)), -L2*math.sin(np.deg2rad(t1)+np.deg2rad(t2))],
                [L1*math.cos(np.deg2rad(t1))+ L2*math.cos(np.deg2rad(t1)+np.deg2rad(t2)), L2*math.cos(np.deg2rad(t1)+np.deg2rad(t2))]])
    return J

def ik_differential(L1, L2, t1, t2, targetX, targetY):
    xc = forward_kinematics(L1, L2, t1, t2)
    print(xc)
    print(targetX)
    print(targetY)

    diff = np.array([targetX - xc[0], targetY - xc[1]], dtype=float) # this bit of code sets up a linear path with points every 2mm
    pathLength = np.linalg.norm(diff)
    numPoints = int(pathLength / 2) + 1
    xvals = np.linspace(xc[0], targetX, numPoints)
    yvals = np.linspace(xc[1], targetY, numPoints)

    plt.plot(xvals, yvals, label = 'intended path')
    thetaNew = np.zeros(shape = (np.size(xvals), 2))

    for i in range(np.size(xvals)-1):
        xd = np.asarray([xvals[i+1], yvals[i+1]]) #takes the demand position as the next discrete point on the path
        xc = forward_kinematics(L1, L2, t1, t2)
        xe = xd - xc
        thetaNew[i][0] = t1
        thetaNew[i][1] = t2

        while abs(xe[0]) > 0.1 or abs(xe[1]) > 0.1: #while the error to the point is more than 0.1mm in either x or y
            J = ik_Jacobian(L1,L2, t1, t2)
            jinv = np.linalg.inv(J)
            dtheta = np.matmul(jinv, xe) #in the end I didnt need a constant to keep stability, can add one tho
            
            thetaNew[i+1][0] = dtheta[0]*180/math.pi%360 + t1
            thetaNew[i+1][1] = dtheta[1]*180/math.pi%360 + t2
            if thetaNew[i+1][0] > 180:
                thetaNew[i+1][0]  = thetaNew[i+1][0] -360
            elif thetaNew[i+1][0]  < -180:
                thetaNew[i+1][0]  = thetaNew[i+1][0]  + 360    
            if thetaNew[i+1][1]  > 180:
                thetaNew[i+1][1]  = thetaNew[i+1][1] -360
            elif thetaNew[i+1][1]  < -180:
                thetaNew[i+1][1]  = thetaNew[i+1][1]  + 360
            
            t1 = float(thetaNew[i+1][0])
            t2 = float(thetaNew[i+1][1])
            xc = forward_kinematics(L1, L2, t1, t2)
            xe = xd - xc
    thetaNew = np.around(thetaNew, 2)

    return thetaNew

viaPoints = np.asarray([[80,80],
                    [0,130],
                    [30,70],])

viaAngle = np.asarray([[8, 99],
                    [17, 97],
                    [-1, 135]])


# Example usage:
if __name__ == "__main__":
    micro = ArduinoCommunication(port="COM4", baudrate=115200)
    gui = GUI(micro)
    try:
        gui.run()
    finally:
        micro.close()
