package org.firstinspires.ftc.teamcode.OpModes.Angle_PID_Tutorial;

import com.acmerobotics.dashboard.config.Config;

@Config
public class PIDConstants {
    public static double Kp = 0.1;
    public static double Ki = 0;
    public static double Kd = 0;

    public static double integralSumLimit = 0.25; // Giới hạn tích phân (Anti-windup)
    public static double a = 0.8;    // Hệ số lọc Low Pass (0 < a < 1)
}