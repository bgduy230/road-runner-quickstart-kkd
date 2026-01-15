package org.firstinspires.ftc.teamcode.OpModes.Angle_PID_Tutorial;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "Static Heading - CtrlAltFTC Implementation")
public class StaticHeading extends LinearOpMode {
    Drivetrain drivetrain = new Drivetrain();


    double integralSum = 0;
    double lastError = 0;
    double lastReference = 0;
    double previousFilterEstimate = 0;

    ElapsedTime timer = new ElapsedTime();

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        drivetrain.init(hardwareMap);

        IMU imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
        imu.resetYaw();

        double targetAngle = Math.toRadians(90);
        lastReference = targetAngle;

        waitForStart();
        timer.reset();

        while (opModeIsActive()) {

            double currentAngle = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);


            double error = angleWrap(targetAngle - currentAngle);
            double dt = timer.seconds();

            if (dt > 0) {

                double errorChange = (error - lastError);
                double currentFilterEstimate = (PIDConstants.a * previousFilterEstimate) + (1 - PIDConstants.a) * errorChange;
                double derivative = currentFilterEstimate / dt;
                previousFilterEstimate = currentFilterEstimate;

                integralSum += (error * dt);


                if (integralSum > PIDConstants.integralSumLimit) integralSum = PIDConstants.integralSumLimit;
                if (integralSum < -PIDConstants.integralSumLimit) integralSum = -PIDConstants.integralSumLimit;

                if (targetAngle != lastReference) integralSum = 0;


                double out = (PIDConstants.Kp * error) + (PIDConstants.Ki * integralSum) + (PIDConstants.Kd * derivative);
                drivetrain.power(out);

                lastError = error;
                lastReference = targetAngle;
                timer.reset();

                telemetry.addData("Target (Deg)", Math.toDegrees(targetAngle));
                telemetry.addData("Current (Deg)", Math.toDegrees(currentAngle));
                telemetry.addData("Error (Deg)", Math.toDegrees(error));
                telemetry.update();
            }
        }
    }

    public double angleWrap(double radians) {
        while (radians > Math.PI) radians -= 2 * Math.PI;
        while (radians < -Math.PI) radians += 2 * Math.PI;
        return radians;
    }
}