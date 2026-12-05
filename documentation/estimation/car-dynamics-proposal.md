# Car model for the follow estimator

`ugv_estimator` steps this process between camera frames. This page is that process. The measurement is [`ekf-measurement-model-design.md`](ekf-measurement-model-design.md).

A steering command and a throttle command enter the filter. The measurement on a camera frame is the beacon pose or the LED pixels from that frame. The commands reach the chassis through the autopilot's controllers and through the steering servo and the motor controller. A model fitted from field logs is a model of that hardware. For each controller the fit reports three quantities. No values are assigned here, and none of them is a pass criterion.

- **Delay.** The pure time shift from the command to the start of the response.
- **Performance.** The repeatable response after that shift: time constant, gain, slew, and dead zone.
- **Consistency.** The residual of the hardware about that repeatable response.

Mass, inertia, tire parameters, delays, and controller response for this car are unmeasured. Numbers fitted to other vehicles stay with those vehicles.

## 1. Filter

An extended Kalman filter linearizes a nonlinear process and a nonlinear measurement about the current estimate [1]. The process function takes the previous state and the command. This model adds no process noise on a predict. The package adds `PROCESS_NOISE_STD` on each predict; that addition is not part of this model. The measurement function takes the state to the measurement [1].

The command depends on the mode. The turn-rate controller and the desired-speed-to-throttle controller run in every mode except Hold and Manual [2], [3]. In Manual the command is the steering and throttle input itself. In Guided, direct steering and throttle can be supplied as the input; the steering-speed scaling is then left unused [4]. The follow controller's yaw-rate and thrust setpoints are a third cut. The filter reads the Manual command, the car's RC input (decided 2026-12-03, `evader-ekf-design.md` §4.1). When the drone drives the car it is a user that supplies that same Manual command (Section 6).

## 2. Controllers and actuators

On a car with separate steering and throttle, ArduPilot assigns the steering servo to RC output 1 (`SERVO1_FUNCTION` 26, Ground Steering) and the motor ESC to RC output 3 (`SERVO3_FUNCTION` 70, Throttle) [5].

Two different delays sit in front of the chassis [6]. A pure delay shifts the command and leaves its shape alone. It covers communication, computation, and sampling. The dynamic delay is the response of the actuator and of the low-level control inside it. Steering is modeled as a first-order lag driven by the delayed command, provided the hardware is close to that response [6]:

$$\dot{\delta} + \frac{1}{T_c}\delta = d(t - \tau)$$

$T_c$ is the time constant, $d$ is the commanded steer angle, and $\tau$ is the pure delay [6]. In discrete time that pure delay is a whole number of sample periods [6]. The same first-order lag is written with the achieved angle $\delta_a$ as a state and the desired angle as the command, $\dot{\delta}_a = K_\delta(\delta - \delta_a)$, with $K_\delta = 1/T_c$ [7]. The longitudinal command admits the same lag [7]. Their published fit of $K_\delta$ is for a simulated passenger car and is not a parameter of this car.

The lag is identified from a step of the actuator command, by fitting the recorded angle to the first-order response [7]. The pure delay and the time constant can change over time, and they are not known at design time [6].

Throttle has the same structure, plus two limits ArduPilot already names. `MOT_SLEWRATE` limits how fast the throttle output changes; a value of 100 allows the output to traverse its full range in one second, and zero disables the limit [3]. `ATC_ACCEL_MAX` and `ATC_DECEL_MAX` are set to the vehicle's physical acceleration limits [3]. Many ESCs have a dead zone between zero throttle and the throttle at which the motor starts [4]. All three are unmeasured for this car.

Below the bicycle model, an RC car of this kind runs a steering-servo loop and a traction-motor loop [8]. The bicycle model sees the motor duty cycle and the steer angle those loops produce [8]. A fixed computation delay is handled by integrating the model forward across that interval [8]. The same split is used here. The chassis sees the achieved steer angle and the achieved motor command. The map from the autopilot's steering output to road-wheel angle, and from its throttle output to the motor duty cycle, is the actuator model. Its delay, time constant, gain, slew, and dead zone are unmeasured.

The ArduPilot firmware gains are a tuning interface, not this model. The turn-rate loop is judged by how `pidachieved` follows `piddesired` [2]. The speed loop is judged the same way [3]. The field fit replaces that comparison with an input-output response: delay, the repeatable transient, and the residual.

The fit is offline. It reads the logged command and the logged response. It does not run in the estimator, and it does not read simulation truth. The model is never identical to the hardware [6]. That mismatch is the consistency report: the residual of delay and of the dynamic response. The residual is reported. It is not added on a predict, and it is not given a threshold.

Manual and Guided are different controllers, so the fit is per mode [2], [3].

## 3. Chassis

With the actuator state known, the planar model is the single-track model [8]. The state at the center of gravity is position $(X, Y)$, heading $\varphi$, body longitudinal and lateral velocity $v_x$ and $v_y$, and yaw rate $\omega$:

$$\begin{aligned}
\dot{X} &= v_x\cos\varphi - v_y\sin\varphi \\
\dot{Y} &= v_x\sin\varphi + v_y\cos\varphi \\
\dot{\varphi} &= \omega \\
\dot{v}_x &= \frac{1}{m}\left(F_{r,x} - F_{f,y}\sin\delta_a + m v_y\omega\right) \\
\dot{v}_y &= \frac{1}{m}\left(F_{r,y} + F_{f,y}\cos\delta_a - m v_x\omega\right) \\
\dot{\omega} &= \frac{1}{I_z}\left(F_{f,y} l_f\cos\delta_a - F_{r,y} l_r\right)
\end{aligned}$$

Pitch, roll, and load transfer are omitted [8]. The published RC model is rear-wheel drive and puts no longitudinal force on the front wheel [8]. The sim plugin drives the rear wheels only. Whether the field car is rear-wheel drive is not established. Wheel speed is not measured, so combined slip is omitted [8]. The rear longitudinal force is a DC motor command with rolling resistance and a speed-squared drag [8],

$$F_{r,x} = (C_{m1} - C_{m2} v_x)\,d_a - C_r - C_d v_x^2$$

with $d_a$ the achieved motor command. Every coefficient is unmeasured.

The lateral force has two published forms. The linear tire force is one cornering stiffness per axle, $F_{c,i} = -C_{\alpha i}\alpha_i$ [9]. It is the small-slip model. The slip angle has speed in the denominator, so this tire model is singular at a stop [9]. The kinematic bicycle model stays defined at zero speed. Its inputs are the front steer angle and the longitudinal acceleration, the rear wheels are unsteered, and the geometry to identify is the pair of axle distances $l_f$ and $l_r$ [9]. A simplified Pacejka curve is the lateral force used when the tires saturate [8]. Which form this car needs is open.

On a full-size vehicle model, a kinematic bicycle model stayed consistent with a 9-degree-of-freedom model when lateral acceleration remained under $0.5\,\mu g$, with $\mu$ the friction of that study [10]. That bound is not a bound for this car.

At a stop, and below a speed that has not been identified, the process model is the kinematic bicycle model. Above that speed it is the dynamic model driven by $\delta_a$ and $d_a$. The switch speed is open. No number is proposed.

The published states are at the center of gravity [8]. This car's body origin is not a measured center of gravity. Mass, yaw inertia, and the two axle distances are unmeasured. The mass, inertia, and axle positions in the sim model are placeholders.

## 4. Measurements

One camera frame is one measurement. The detector already emits LED pixels and, when identification succeeds, a beacon pose. Both are functions of that frame. An update uses one of them.

The pixel measurement is the pinhole image of each identified LED [11]. Radial distortion is part of that camera model [11]. The detector already passes the calibrated distortion into the pose solve. Each LED position in the car frame is known geometry. The camera pose at the capture time is an input to the measurement, not a state of the car.

The pose measurement is the beacon pose in the camera frame, from the same car pose and the same camera pose.

Measurement noise is unmeasured. The reprojection residual of one frame is not that noise.

## 5. What a field fit returns

For steering and for throttle, in each mode that was logged:

- delay, as a number of sample periods [6]
- the repeatable response: time constant, gain, slew, and dead zone [3], [4], [6], [7]
- the residual about that response [6]

For the chassis, the axle distances, mass, yaw inertia, and the tire coefficients, when the records support them. A fit that folds the controller into the chassis does not meet this proposal.

The flight-controller log already records RC input, servo output, and the throttle and steering messages. The fit uses those cuts. A fit from servo pulse to motion is the actuator and the chassis. A fit from desired turn rate and desired speed to motion includes the autopilot controllers as well. The Gazebo joint gains are neither fit. Host-side parameter pooling and replay-cohort scoring live in [`model-verification-harness-design.md`](model-verification-harness-design.md).

## 6. Open

- Settled 2026-12-03: when the drone drives the car it supplies the Manual command, the car's RC input (`evader-ekf-design.md` §4.1, §8). The chassis gains no controller state and no quad state.
- Linear tire or Pacejka, and the speed at which the kinematic model takes over. The $0.5\,\mu g$ result is not that speed [10].
- Whether the field car is rear-wheel drive [8].
- The integrator. Forecast trials of the kinematic and dynamic models have used Euler steps of 100 ms and 200 ms on a passenger car [9]. The step used here is undecided, and the discrete delay is an integer number of those steps [6].
- The process-noise and measurement-noise magnitudes.

## References

[1] G. Welch and G. Bishop, "An Introduction to the Kalman Filter,"
    Dept. of Computer Science, Univ. of North Carolina at Chapel Hill,
    Chapel Hill, NC, Rep. TR 95-041, 2004. [Online]. Available:
    https://techreports.cs.unc.edu/papers/95-041.pdf.

[2] ArduPilot Dev Team, "Tuning Turn Rate," *Rover documentation*.
    [Online]. Available:
    https://ardupilot.org/rover/docs/rover-tuning-steering-rate.html.
    Accessed: Dec. 3, 2026.

[3] ArduPilot Dev Team, "Tuning Speed and Throttle," *Rover
    documentation*. [Online]. Available:
    https://ardupilot.org/rover/docs/rover-tuning-throttle-and-speed.html.
    Accessed: Dec. 3, 2026.

[4] ArduPilot Dev Team, "Motor and Servo Configuration," *Rover
    documentation*. [Online]. Available:
    https://ardupilot.org/rover/docs/rover-motor-and-servo-configuration.html.
    Accessed: Dec. 3, 2026.

[5] ArduPilot Dev Team, "Motor and Servo Connections," *Rover
    documentation*. [Online]. Available:
    https://ardupilot.org/rover/docs/rover-motor-and-servo-connections.html.
    Accessed: Dec. 3, 2026.

[6] W. Kennedy, "Adaptive Steering Actuator Delay Compensation for a
    Vehicle Lateral Control System," Auburn Univ., Auburn, AL, 2023.
    [Online]. Available:
    https://etd.auburn.edu/bitstream/handle/10415/8690/Thesis_draft.pdf.

[7] D. Kalaria, Q. Lin, and J. M. Dolan, "Delay-aware Robust Control
    for Safe Autonomous Driving," in *IV 2022*, 2022. [Online].
    Available: https://arxiv.org/pdf/2109.07101.

[8] A. Liniger, A. Domahidi, and M. Morari, "Optimization-based
    autonomous racing of 1:43 scale RC cars," *Optim. Control Appl.
    Methods*, vol. 36, no. 5, pp. 628–647, 2015,
    doi: 10.1002/oca.2123.

[9] J. Kong, M. Pfeiffer, G. Schildbach, and F. Borrelli, "Kinematic
    and dynamic vehicle models for autonomous driving control design,"
    in *2015 IEEE Intell. Vehicles Symp. (IV)*, Seoul, South Korea,
    2015, pp. 1094–1099, doi: 10.1109/ivs.2015.7225830.

[10] P. Polack, F. Altché, B. d'Andréa-Novel, and A. de La Fortelle,
     "Guaranteeing consistency in a motion planning and control
     architecture using a kinematic bicycle model," in *Amer. Control
     Conf.*, Milwaukee, WI, USA, 2018. [Online]. Available:
     https://arxiv.org/pdf/1804.08290.

[11] Z. Zhang, "A Flexible New Technique for Camera Calibration,"
     Microsoft Research, Rep. MSR-TR-98-71, 1998. [Online]. Available:
     https://www.microsoft.com/en-us/research/wp-content/uploads/2016/02/tr98-71.pdf.
