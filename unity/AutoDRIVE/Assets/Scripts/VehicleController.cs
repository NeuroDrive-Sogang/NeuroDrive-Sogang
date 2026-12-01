using System.Collections;
using System.Collections.Generic;
using UnityEngine;

public class VehicleController : MonoBehaviour
{
    /*
    This script actuates the drive and steering actuators in order to control
    the motion of the vehicle.

    While throttle (for both forward and reverse drive) and steering inputs can
    be controlled manually/autonomously, the brakes are automatically applied
    unless the throttle input is non-zero.

    If steerable, the individual turning angles for left and right wheels are calculated
    using the commanded steering angle based on the Ackermann steering geometry
    defined by the wheelbase and track width parameters.
    */

    private float ThrottleInput;
    private float SteeringInput;

    public enum InputType { Default, F710, Xbox, G29 };
    public InputType HMIType = InputType.Default; // Set input type
    public GameObject Vehicle;
    public Rigidbody VehicleRigidBody;
    public Vector3 COM;
    public WheelCollider FrontLeftWheelCollider, FrontRightWheelCollider;
    public WheelCollider RearLeftWheelCollider, RearRightWheelCollider;
    public Transform FrontLeftWheelTransform, FrontRightWheelTransform;
    public Transform RearLeftWheelTransform, RearRightWheelTransform;
    public enum DriveType {IRWD, IFWD, IAWD, CRWD, CFWD, CAWD, SkidSteer};
    public DriveType driveType = DriveType.IRWD; // Set drive type
    public enum BrakeType {CAWB, CRWB, IAWB, IRWB};
    public BrakeType brakeType = BrakeType.CAWB; // Set brake type
    public enum SteerType {FrontWheelSteer, FourWheelSteer, WedgeWheelSteer};
    public SteerType steerType = SteerType.FrontWheelSteer; // Set steer type
    public float ThrottleLimit = 1.0f; // norm%
    public float SteeringRate = 315.789f; // deg/s (w.r.t. physics timestep)
    public float Wheelbase = 141.54f; // mm
    public float TrackWidth = 153f; // mm
    public float WheelRadius = 0.0325f;// m
    public float MotorTorque = 2.352f; // N-m
    public float SteeringLimit = 30f; // deg
    public float LinearGain = 6.8f;
    public float AngularGain = 0.008f;
    [Range(-1,1)] public float AutonomousThrottle = 0;
    [Range(-1,1)] public float AutonomousSteering = 0;
    public int DrivingMode = 0; // Driving mode: 0 is manual, 1 is autonomous
    // ---- Real car model: measured on the vehicle 2026-11-25 (clean_ws/docs/SIM_REAL_CALIBRATION.md) ----
    // Off = original AutoDRIVE behaviour. On (autonomous mode only) = AutonomousThrottle is the VESC duty
    // divided by RealDutyLimit, and the car follows the measured speed response instead of MotorTorque.
    [Header("Real car model (measured 2026-11-25)")]
    public bool RealCarModel = false;
    public float RealDutyLimit = 0.09f;        // duty when AutonomousThrottle = 1
    public float RealSpeedPerDuty = 16.5f;     // m/s per unit duty above RealStartDuty
    public float RealStartDuty = 0.0225f;      // below this duty the car does not move
    public float RealTauSpeedUp = 0.52f;       // s, speed rising towards the target
    public float RealTauSlowDown = 0.45f;      // s, speed falling towards a non-zero target
    public float RealTauDutyZero = 0.29f;      // s, duty inside the dead band (0.9 m/s stops in about 0.26 m)
    public float RealMaxAccel = 6f;            // m/s^2, safety clamp
    public float RealHoldSpeed = 0.02f;        // m/s, below this at duty ~0 the wheels are held
    public float RealHoldBrakeTorque = 0.05f;  // N-m per wheel while held
    public float RealSteeringRate = 200f;      // deg/s, how fast the wheel angle changes (servo speed), both directions
    public float RealSteeringDelay = 0f;       // s, dead time before a new steering command acts
    public float RealThrottleDelay = 0f;       // s, dead time before a new duty acts
    public float RealTargetSpeed = 0f;         // display only (m/s)
    public float RealForwardSpeed = 0f;        // display only (m/s)

    // Commands of the last physics steps, to read them back RealThrottleDelay / RealSteeringDelay later.
    private const int RealDelayLineLength = 2048;
    private readonly float[] realThrottleLine = new float[RealDelayLineLength];
    private readonly float[] realSteeringLine = new float[RealDelayLineLength];
    private int realLineHead = 0;
    private float realThrottle = 0; // AutonomousThrottle after the dead time
    private float realSteering = 0; // AutonomousSteering after the dead time

    private float DriveTorque = 0; // N-m
    private float BrakeTorque = 0; // N-m
    private float SteeringAngle = 0; // deg
    private bool MouseHold;
	private float MouseStart;

    private float lastSteeringAngle = 0;
    private float angularInput = 0;
    private float linearInput = 0;

    private float currentT = 0;
    private float currentS = 0;

    public int CurrentDrivingMode
    {
        get { return DrivingMode; }
    }

    public float CurrentThrottle
    {
        get { return currentT; }
        set { AutonomousThrottle = Mathf.Clamp(value, -1.0f, 1.0f); }
    }

    public float CurrentSteeringAngle
    {
        get { return currentS; }
        set { AutonomousSteering = Mathf.Clamp(value, -1.0f, 1.0f); }
    }

    void Start()
    {
        VehicleRigidBody.centerOfMass = COM; // Set COM
    }

    public void GetInput()
  	{
        // THROTTLE INPUT
        if (HMIType == InputType.Default) ThrottleInput = Input.GetAxis("Vertical");
        if (HMIType == InputType.F710) ThrottleInput = Input.GetAxis("Vertical F710");
        if (HMIType == InputType.Xbox) ThrottleInput = Input.GetAxis("Vertical Xbox");
        if (HMIType == InputType.G29) ThrottleInput = Input.GetAxis("Vertical G29");

        // STEERING INPUT

        // Continuous control using mouse
        if (HMIType == InputType.Default && Input.GetMouseButton(0))
        {
            float MousePosition = Input.mousePosition.x; // Get the mouse position
            // Check if its the first time pressing down on mouse button
            if (!MouseHold)
            {
                MouseHold = true; // The mouse button is held down
                MouseStart = MousePosition;   // Set the reference position for tracking mouse movement
            }
            SteeringInput = -Mathf.Clamp((MousePosition - MouseStart)/(Screen.width/6), -1, 1); // Clamp the steering command in range of [-1, 1]
        }

        // Discrete control using keyboard
        else
        {
            MouseHold = false; // The mouse button is released
            if (HMIType == InputType.Default) SteeringInput = -Input.GetAxis("Horizontal");
            if (HMIType == InputType.F710) SteeringInput = -Input.GetAxis("Horizontal F710");
            if (HMIType == InputType.Xbox) SteeringInput = -Input.GetAxis("Horizontal Xbox");
            if (HMIType == InputType.G29) SteeringInput = -Input.GetAxis("Horizontal G29");
        }
  	}

  	private void Steer()
  	{
        if(DrivingMode == 0) SteeringAngle = -SteeringInput*SteeringLimit; // Manual Driving
        else if(RealCarModel) // Measured servo: dead time (DelayRealCommands), then a constant turning speed in both directions
        {
            SteeringAngle = Mathf.MoveTowards(SteeringAngle, -realSteering*SteeringLimit, RealSteeringRate*Time.fixedDeltaTime);
            lastSteeringAngle = SteeringAngle;
        }
        else // Autonomous Driving
        {
            if(AutonomousSteering > (lastSteeringAngle/SteeringLimit))
            {
                SteeringAngle -= SteeringRate*Time.deltaTime; // Decrement steering angle
                if(SteeringAngle <= -AutonomousSteering*SteeringLimit) SteeringAngle = -AutonomousSteering*SteeringLimit; // Limit to setpoint
            }
            else
            {
                SteeringAngle += SteeringRate*Time.deltaTime; // Increment steering angle
                if(SteeringAngle >= -AutonomousSteering*SteeringLimit) SteeringAngle = -AutonomousSteering*SteeringLimit; // Limit to setpoint
            }
            lastSteeringAngle = SteeringAngle; // Update previous steering angle
        }

        //Debug.Log("Steering Angle: " + SteeringAngle);
        //Debug.Log("Left Wheel Angle: " + Mathf.Rad2Deg*(Mathf.Atan((2*Wheelbase*Mathf.Tan(Mathf.Deg2Rad*(SteeringAngle)))/((2*Wheelbase)+(TrackWidth*Mathf.Tan(Mathf.Deg2Rad*(SteeringAngle)))))));
        //Debug.Log("Right Wheel Angle: " + Mathf.Rad2Deg*(Mathf.Atan((2*Wheelbase*Mathf.Tan(Mathf.Deg2Rad*(SteeringAngle)))/((2*Wheelbase)-(TrackWidth*Mathf.Tan(Mathf.Deg2Rad*(SteeringAngle)))))));

        if(steerType==SteerType.FrontWheelSteer)  // Front-Wheel Ackermann Steering
        {
            FrontLeftWheelCollider.steerAngle = Mathf.Rad2Deg*(Mathf.Atan((2*Wheelbase*Mathf.Tan(Mathf.Deg2Rad*(SteeringAngle)))/((2*Wheelbase)+(TrackWidth*Mathf.Tan(Mathf.Deg2Rad*(SteeringAngle))))));
    	    FrontRightWheelCollider.steerAngle = Mathf.Rad2Deg*(Mathf.Atan((2*Wheelbase*Mathf.Tan(Mathf.Deg2Rad*(SteeringAngle)))/((2*Wheelbase)-(TrackWidth*Mathf.Tan(Mathf.Deg2Rad*(SteeringAngle))))));
            RearLeftWheelCollider.steerAngle = 0.0f;
    	    RearRightWheelCollider.steerAngle = 0.0f;
        }
        else if(steerType==SteerType.FourWheelSteer) // Four-Wheel Ackermann Steering
        {
            FrontLeftWheelCollider.steerAngle = Mathf.Rad2Deg*(Mathf.Atan((2*Wheelbase*Mathf.Tan(Mathf.Deg2Rad*(SteeringAngle)))/((2*Wheelbase)+(TrackWidth*Mathf.Tan(Mathf.Deg2Rad*(SteeringAngle))))));
    	    FrontRightWheelCollider.steerAngle = Mathf.Rad2Deg*(Mathf.Atan((2*Wheelbase*Mathf.Tan(Mathf.Deg2Rad*(SteeringAngle)))/((2*Wheelbase)-(TrackWidth*Mathf.Tan(Mathf.Deg2Rad*(SteeringAngle))))));
            RearLeftWheelCollider.steerAngle = -Mathf.Rad2Deg*(Mathf.Atan((2*Wheelbase*Mathf.Tan(Mathf.Deg2Rad*(SteeringAngle)))/((2*Wheelbase)+(TrackWidth*Mathf.Tan(Mathf.Deg2Rad*(SteeringAngle))))));
    	    RearRightWheelCollider.steerAngle = -Mathf.Rad2Deg*(Mathf.Atan((2*Wheelbase*Mathf.Tan(Mathf.Deg2Rad*(SteeringAngle)))/((2*Wheelbase)-(TrackWidth*Mathf.Tan(Mathf.Deg2Rad*(SteeringAngle))))));
        }
        else if(steerType==SteerType.WedgeWheelSteer) // Four-Wheel Wedge Steering (Crab-Walk)
        {
            FrontLeftWheelCollider.steerAngle = SteeringAngle;
    	    FrontRightWheelCollider.steerAngle = SteeringAngle;
            RearLeftWheelCollider.steerAngle = SteeringAngle;
    	    RearRightWheelCollider.steerAngle = SteeringAngle;
        }
  	}

    private void Drive()
  	{
        //Debug.Log("RPM: " + (RearLeftWheelCollider.rpm + RearRightWheelCollider.rpm)/2); // Average wheel speed (RPM)
        //Debug.Log("Speed: " + (Mathf.PI*0.065)*((RearLeftWheelCollider.rpm + RearRightWheelCollider.rpm)/120)); // Average vehicle speed (m/s)

        if(RealCarModel && DrivingMode != 0) { DriveRealCar(); return; } // measured real-car response

        if(DrivingMode == 0) DriveTorque = ThrottleLimit*ThrottleInput*MotorTorque; // Manual Driving
        else DriveTorque = ThrottleLimit*AutonomousThrottle*MotorTorque; // Autonomous Driving

        BrakeTorque = MotorTorque; // Compute brake torque

        if(DriveTorque == 0)
        {
            FrontLeftWheelCollider.motorTorque = 0;
            FrontRightWheelCollider.motorTorque = 0;
            RearLeftWheelCollider.motorTorque = 0;
            RearRightWheelCollider.motorTorque = 0;
            if(brakeType==BrakeType.CAWB)
            {
                RearLeftWheelCollider.brakeTorque = BrakeTorque;
                RearRightWheelCollider.brakeTorque = BrakeTorque;
                FrontLeftWheelCollider.brakeTorque = BrakeTorque;
                FrontRightWheelCollider.brakeTorque = BrakeTorque;
            }
            if(brakeType==BrakeType.CRWB)
            {
                RearLeftWheelCollider.brakeTorque = BrakeTorque;
                RearRightWheelCollider.brakeTorque = BrakeTorque;
                FrontLeftWheelCollider.brakeTorque = 0;
                FrontRightWheelCollider.brakeTorque = 0;
            }
        }
        else
        {
            if(DriveTorque < 0 && brakeType==BrakeType.IAWB)
            {
                FrontLeftWheelCollider.motorTorque = 0;
                FrontRightWheelCollider.motorTorque = 0;
                RearLeftWheelCollider.motorTorque = 0;
                RearRightWheelCollider.motorTorque = 0;
                RearLeftWheelCollider.brakeTorque = -DriveTorque;
                RearRightWheelCollider.brakeTorque = -DriveTorque;
                FrontLeftWheelCollider.brakeTorque = -DriveTorque;
                FrontRightWheelCollider.brakeTorque = -DriveTorque;
            }
            else if(DriveTorque < 0 && brakeType==BrakeType.IRWB)
            {
                FrontLeftWheelCollider.motorTorque = 0;
                FrontRightWheelCollider.motorTorque = 0;
                RearLeftWheelCollider.motorTorque = 0;
                RearRightWheelCollider.motorTorque = 0;
                RearLeftWheelCollider.brakeTorque = -DriveTorque;
                RearRightWheelCollider.brakeTorque = -DriveTorque;
                FrontLeftWheelCollider.brakeTorque = 0;
                FrontRightWheelCollider.brakeTorque = 0;
            }
            else
            {
                FrontLeftWheelCollider.brakeTorque = 0;
                FrontRightWheelCollider.brakeTorque = 0;
                RearLeftWheelCollider.brakeTorque = 0;
                RearRightWheelCollider.brakeTorque = 0;
                if(driveType==DriveType.IRWD) // RWD with independent actuators
                {
                    RearLeftWheelCollider.motorTorque = DriveTorque;
                    RearRightWheelCollider.motorTorque = DriveTorque;
                }
                else if(driveType==DriveType.IFWD) // FWD with independent actuators
                {
                    FrontLeftWheelCollider.motorTorque = DriveTorque;
                    FrontRightWheelCollider.motorTorque = DriveTorque;
                }
                else if(driveType==DriveType.IAWD) // AWD with independent actuators
                {
                    FrontLeftWheelCollider.motorTorque = DriveTorque;
                    FrontRightWheelCollider.motorTorque = DriveTorque;
                    RearLeftWheelCollider.motorTorque = DriveTorque;
                    RearRightWheelCollider.motorTorque = DriveTorque;
                }
                else if(driveType==DriveType.CRWD)  // FWD with common actuator
                {
                    RearLeftWheelCollider.motorTorque = DriveTorque/2;
                    RearRightWheelCollider.motorTorque = DriveTorque/2;
                }
                else if(driveType==DriveType.CFWD) // FWD with common actuator
                {
                    FrontLeftWheelCollider.motorTorque = DriveTorque/2;
                    FrontRightWheelCollider.motorTorque = DriveTorque/2;
                }
                else if(driveType==DriveType.CAWD) // AWD with common actuator
                {
                    FrontLeftWheelCollider.motorTorque = DriveTorque/4;
                    FrontRightWheelCollider.motorTorque = DriveTorque/4;
                    RearLeftWheelCollider.motorTorque = DriveTorque/4;
                    RearRightWheelCollider.motorTorque = DriveTorque/4;
                }
            }
        }
  	}

    // Real car model. target speed = RealSpeedPerDuty*(|duty| - RealStartDuty), 0 inside the dead band;
    // the speed moves to the target with a time constant. Unity's own losses (wheel damping, rigidbody
    // drag) are cancelled, so the response is the measured one whatever MotorTorque and damping are set to.
    private void DriveRealCar()
    {
        float duty = Mathf.Clamp(realThrottle, -1f, 1f)*RealDutyLimit;
        float magnitude = Mathf.Abs(duty);
        bool coasting = magnitude <= RealStartDuty;
        float target = coasting ? 0f : Mathf.Sign(duty)*RealSpeedPerDuty*(magnitude - RealStartDuty);
        float speed = VehicleRigidBody.transform.InverseTransformDirection(VehicleRigidBody.linearVelocity).z; // forward, m/s
        float tau = coasting ? RealTauDutyZero : (Mathf.Abs(target) > Mathf.Abs(speed) ? RealTauSpeedUp : RealTauSlowDown);
        float dt = Time.fixedDeltaTime;
        float next = target + (speed - target)*Mathf.Exp(-dt/Mathf.Max(tau, 0.01f)); // speed one physics step later
        float accel = Mathf.Clamp((next - speed)/dt, -RealMaxAccel, RealMaxAccel);
        accel += VehicleRigidBody.linearDamping*speed; // cancel the rigidbody linear drag

        WheelCollider[] wheels = { FrontLeftWheelCollider, FrontRightWheelCollider, RearLeftWheelCollider, RearRightWheelCollider };
        float inertiaMass = VehicleRigidBody.mass;
        foreach (WheelCollider wheel in wheels) inertiaMass += 0.5f*wheel.mass; // each rolling wheel adds m/2
        float force = inertiaMass*accel;
        bool hold = coasting && Mathf.Abs(speed) < RealHoldSpeed;
        foreach (WheelCollider wheel in wheels)
        {
            float wheelSpeed = wheel.rpm*2f*Mathf.PI/60f; // rad/s
            wheel.motorTorque = hold ? 0f : force*wheel.radius/wheels.Length + wheel.wheelDampingRate*wheelSpeed; // + cancels wheel damping
            wheel.brakeTorque = hold ? RealHoldBrakeTorque : 0f;
        }
        DriveTorque = AutonomousThrottle*MotorTorque; // keeps the reported throttle equal to the input
        RealTargetSpeed = target;
        RealForwardSpeed = speed;
    }

    // Real car model: the commands reach the motor and the servo a little late (dead time). Called once per
    // physics step; keeps the last commands and hands out the ones from RealThrottleDelay / RealSteeringDelay ago.
    private void DelayRealCommands()
    {
        realLineHead = (realLineHead + 1) % RealDelayLineLength;
        realThrottleLine[realLineHead] = AutonomousThrottle;
        realSteeringLine[realLineHead] = AutonomousSteering;
        realThrottle = realThrottleLine[RealLineIndex(RealThrottleDelay)];
        realSteering = realSteeringLine[RealLineIndex(RealSteeringDelay)];
    }

    private int RealLineIndex(float delaySeconds)
    {
        int steps = Mathf.Clamp(Mathf.RoundToInt(delaySeconds/Time.fixedDeltaTime), 0, RealDelayLineLength - 1);
        return (realLineHead - steps + RealDelayLineLength) % RealDelayLineLength;
    }

    private void ExtendedDifferentialDrive()
  	{
        //Debug.Log("RPM: " + (RearLeftWheelCollider.rpm + RearRightWheelCollider.rpm)/2); // Average wheel speed (RPM)
        //Debug.Log("Speed: " + (Mathf.PI*0.065)*((RearLeftWheelCollider.rpm + RearRightWheelCollider.rpm)/120)); // Average vehicle speed (m/s)

        if (DrivingMode == 0) linearInput = ThrottleInput; // Manual Driving
        else linearInput = AutonomousThrottle; // Autonomous Driving

        if (DrivingMode == 0) angularInput = SteeringInput; // Manual Driving
        else angularInput = AutonomousSteering; // Autonomous Driving

        if(linearInput == 0 && angularInput ==0)
        {
            RearLeftWheelCollider.motorTorque = 0;
            RearRightWheelCollider.motorTorque = 0;
            RearLeftWheelCollider.brakeTorque = MotorTorque;
            RearRightWheelCollider.brakeTorque = MotorTorque;
            FrontLeftWheelCollider.motorTorque = 0;
            FrontRightWheelCollider.motorTorque = 0;
            FrontLeftWheelCollider.brakeTorque = MotorTorque;
            FrontRightWheelCollider.brakeTorque = MotorTorque;
        }
        else
        {
            FrontLeftWheelCollider.brakeTorque = 0;
            FrontRightWheelCollider.brakeTorque = 0;
            RearLeftWheelCollider.brakeTorque = 0;
            RearRightWheelCollider.brakeTorque = 0;
            FrontLeftWheelCollider.motorTorque = ((LinearGain*2*linearInput) - (AngularGain*angularInput*TrackWidth))/(2*WheelRadius);
            FrontRightWheelCollider.motorTorque = ((LinearGain*2*linearInput) + (AngularGain*angularInput*TrackWidth))/(2*WheelRadius);
            RearLeftWheelCollider.motorTorque = ((LinearGain*2*linearInput) - (AngularGain*angularInput*TrackWidth))/(2*WheelRadius);
            RearRightWheelCollider.motorTorque = ((LinearGain*2*linearInput) + (AngularGain*angularInput*TrackWidth))/(2*WheelRadius);
        }
  	}

  	private void UpdateWheelPoses()
  	{
    		UpdateWheelPose(FrontLeftWheelCollider, FrontLeftWheelTransform);
    		UpdateWheelPose(FrontRightWheelCollider, FrontRightWheelTransform);
    		UpdateWheelPose(RearLeftWheelCollider, RearLeftWheelTransform);
    		UpdateWheelPose(RearRightWheelCollider, RearRightWheelTransform);
  	}

  	private void UpdateWheelPose(WheelCollider _collider, Transform _transform)
  	{
    		Vector3 _pos = _transform.position;
    		Quaternion _quat = _transform.rotation;
    		_collider.GetWorldPose(out _pos, out _quat);
    		_transform.position = _pos;
    		_transform.rotation = _quat;
  	}

  	void FixedUpdate()
  	{       
            if(DrivingMode==0) VehicleRigidBody.isKinematic = false;
    		GetInput();
            if(driveType!=DriveType.SkidSteer)
            {
                    currentT = DriveTorque/MotorTorque;
                    currentS = -SteeringAngle*(Mathf.PI/180);
                    if(RealCarModel && DrivingMode != 0) DelayRealCommands();
                    Steer(); // Steer like a car for non-skid-steer configurations
                    Drive(); // Drive like a car for non-skid-steer configurations
            }
            else
            {
                    currentT = linearInput;
                    currentS = angularInput*100f;
                    ExtendedDifferentialDrive(); // Do not drive/steer like a car for skid-steer configuration
            }
    		UpdateWheelPoses();
  	}
}
