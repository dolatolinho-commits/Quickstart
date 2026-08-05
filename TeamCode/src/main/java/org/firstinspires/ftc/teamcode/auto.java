package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import  com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;


import org.firstinspires.ftc.teamcode.pedroPathing.Constants;


import java.util.Map;

@Autonomous(name = "Example Auto", group = "Examples")
public class auto extends OpMode {
    private ElapsedTime timer = new ElapsedTime();
    private Follower follower;
    private Timer pathTimer, actionTimer, opmodeTimer;
    private Path PrimeraMov;
    private Path ssegundoMov;
    private Path terceroMov;
    private Path Curve;
    private Path cuartoMov;
    private int pathState;
    private final Pose startPose = new Pose(72, 72, Math.toRadians(90));
    private final Pose primeraLinea = new Pose(72, 102, Math.toRadians(0));
    private final Pose segundaLinea = new Pose(102, 102, Math.toRadians(0));
    private final Pose curva = new Pose(0,83, Math.toRadians(0));
    private final Pose terceraLinea = new Pose(102, 72, Math.toRadians(0));
    private final Pose cuartaLinea = new Pose(72, 72, Math.toRadians(0));



    public void buildPaths() {
        PrimeraMov = new Path(new BezierLine(startPose, primeraLinea));
        PrimeraMov.setTangentHeadingInterpolation();

        ssegundoMov = new Path(new BezierLine(primeraLinea, segundaLinea));
        ssegundoMov.setTangentHeadingInterpolation();

        terceroMov = new Path(new BezierCurve(segundaLinea, curva, terceraLinea));
        terceroMov.setTangentHeadingInterpolation();

        cuartoMov = new Path(new BezierLine(terceraLinea, cuartaLinea));
        cuartoMov.setTangentHeadingInterpolation();

    }


    public void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                follower.followPath(PrimeraMov);
                setPathState(1  );
                break;
            case 1:
                if (!follower.isBusy()) {
                    follower.followPath(ssegundoMov);
                    setPathState(2);
                }
                break;
            case 2:
                if (!follower.isBusy()) {
                    follower.followPath(terceroMov);
                    setPathState(3);
                }
                break;
            case 3:

                if (!follower.isBusy()) {
                    follower.followPath(cuartoMov);
                    setPathState(0  );
                }
        }
    }

    public void setPathState(int pState) {
        pathState = pState;
        pathTimer.resetTimer();
    }
    @Override
    public void loop() {

        follower.update();
        autonomousPathUpdate();
        telemetry.addData("timer", timer.seconds());
        telemetry.addData("path state", pathState);
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.update();
    }

    @Override
    public void init() {
        pathTimer = new Timer();
        opmodeTimer = new Timer();
        opmodeTimer.resetTimer();
        follower = Constants.createFollower(hardwareMap);
        buildPaths();

        follower.setStartingPose(startPose);

    }

    @Override
    public void init_loop() {}


    @Override
    public void start() {
        opmodeTimer.resetTimer();
        setPathState(0);
    }

    @Override
    public void stop() {}

}