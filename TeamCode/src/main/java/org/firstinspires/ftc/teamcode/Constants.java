package org.firstinspires.ftc.teamcode;

import com.pedropathing.control.FilteredPIDFCoefficients;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.Encoder;
import com.pedropathing.ftc.localization.constants.DriveEncoderConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.pedropathing.ftc.FollowerBuilder;
import com.qualcomm.robotcore.hardware.Servo;


public class Constants {

    public static DcMotor armMotor;
    public static Servo spinServo;
    public static CRServo armServo;

    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(6.17)
            .forwardZeroPowerAcceleration(-252.61)
            .lateralZeroPowerAcceleration(-59.7819)
            .centripetalScaling(0.00009)
            .translationalPIDFCoefficients(new PIDFCoefficients(0.0005,0.000001,0.000002,0.00001))
            .headingPIDFCoefficients(new PIDFCoefficients(3,0.09,0.1,0))
            .drivePIDFCoefficients(new FilteredPIDFCoefficients(0.002,0.0001,0.00002,0.6,0.0001));

    public static MecanumConstants driveConstants = new MecanumConstants()
            .leftFrontMotorName("leftMotor")
            .leftRearMotorName("leftMotor")
            .rightFrontMotorName("rightMotor")
            .rightRearMotorName("rightMotor")
            .leftFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .leftRearMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
            .rightRearMotorDirection(DcMotorSimple.Direction.REVERSE)
            .xVelocity(115.9515)
            .yVelocity(52.295);

    public static DriveEncoderConstants localizerConstants = new DriveEncoderConstants()
            .forwardTicksToInches(0.01117)
            .turnTicksToInches(0.0204)
            .robotLength(6.625)
            .robotWidth(17.25)
            .rightFrontMotorName("rightMotor")
            .rightRearMotorName("rightMotor")
            .leftRearMotorName("leftMotor")
            .leftFrontMotorName("leftMotor")
            .leftFrontEncoderDirection(Encoder.FORWARD)
            .rightFrontEncoderDirection(Encoder.REVERSE)
            .leftRearEncoderDirection(Encoder.FORWARD)
            .rightRearEncoderDirection(Encoder.REVERSE);
    public static PathConstraints pathConstraints = new PathConstraints(
            0.995,
            0.1,
            0.1,
            0.007,
            100,
            4,
            10,
            1
    );

    public static Follower createFollower(HardwareMap hardwareMap) {

        armMotor = hardwareMap.get(DcMotor.class, "armMotor");
        armMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        armMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        armMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        spinServo = hardwareMap.get(Servo.class, "spinServo");
        armServo = hardwareMap.get(CRServo.class, "armServo");


        return new FollowerBuilder(followerConstants, hardwareMap)
                .driveEncoderLocalizer(localizerConstants)
                .mecanumDrivetrain(driveConstants)
                .pathConstraints(pathConstraints)
                .build();
    }
}