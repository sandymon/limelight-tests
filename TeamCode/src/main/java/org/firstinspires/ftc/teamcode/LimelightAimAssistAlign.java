package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.util.List;

@TeleOp(name = "Limelight Aim Assist Align", group = "Vision")
public class LimelightAimAssistAlign extends LinearOpMode {

    // Drive motors (rename to your config names)
    private DcMotor leftFront, leftBack, rightFront, rightBack;

    // Limelight
    private Limelight3A limelight;

    // ---------------- TUNING ----------------
    // Turn assist gain: tx(deg) -> turn power
    private static final double KP_TURN_FROM_TX = 0.020;

    // Cap how much “auto” turn we ever add
    private static final double MAX_ASSIST_TURN = 0.20;

    // If driver is turning more than this, do not assist
    private static final double DRIVER_TURN_DEADZONE = 0.25;

    // Only assist if tag is off by at least this many degrees
    private static final double TX_TOLERANCE_DEG = 1.0;

    // Optional: only assist when within this distance (inches). Set to a big number to disable.
    private static final double ASSIST_MAX_RANGE_IN = 40.0;

    private double aprilTagDistanceInches = 0.0;
    private int currentAprilTagID = 0;

    // ---------- OFFSET ----------
    // Desired tx target (deg). If your Limelight is not centered with shooter,
    // set this to a non-zero value so “locked” aim happens when tx == desiredTxDeg.
    // Example: if shots hit left, you might need desiredTxDeg = +2.0 (tune).
    private double desiredTxDeg = 0.0;

    // Adjust desiredTxDeg live
    private boolean prevDpadLeft = false;
    private boolean prevDpadRight = false;
    private boolean prevA = false;

    // Goal IDs (update for your field/alliance targets)
    private final int blueGoal = 20;
    private final int redGoal  = 24;

    @Override
    public void runOpMode() throws InterruptedException {

        // -------- Hardware init --------
        leftFront  = hardwareMap.get(DcMotor.class, "left_front_drive");
        leftBack   = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightFront = hardwareMap.get(DcMotor.class, "right_front_drive");
        rightBack  = hardwareMap.get(DcMotor.class, "right_back_drive");

        // Direction example (match your bot)
        leftFront.setDirection(DcMotor.Direction.REVERSE);

        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // -------- Limelight init --------
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(30);
        limelight.start();


        telemetry.addLine("Limelight Aim Assist Align ready.");
        telemetry.addLine("Driver: left stick = drive/strafe, right stick = turn.");
        telemetry.addLine("Assist adds gentle turn when a goal tag is seen.");
        telemetry.addLine("Dpad Left/Right = adjust offset (desiredTxDeg), A = reset.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // Live offset tuning
            handleOffsetButtons();

            // ----- Driver input -----
            double drive      = -gamepad1.left_stick_y;
            double strafe     =  gamepad1.left_stick_x;
            double driverTurn = -gamepad1.right_stick_x; // flip sign if your turning feels backwards



            // Combine driver + assist
            double turn = clip(driverTurn + driveAssist(driverTurn), -1.0, 1.0);

            mecanumDrive(drive, strafe, turn);

            telemetry.addData("CurrentAprilTagID", currentAprilTagID);
            telemetry.addData("Distance from AprilTag", currentAprilTagID);
            telemetry.addData("DriverTurn", driverTurn);
            telemetry.addData("FinalTurn", turn);
            telemetry.update();
        }

        limelight.stop();
    }


    public double driveAssist(double driverTurn) {
        // ----- Limelight assist -----
        double assistTurn = 0.0;
        boolean assistActive = false;

        LLResult result = limelight.getLatestResult();

        if (result != null && result.isValid() ) {

            // Distance (inches) using your calibrator math from ty
            double rangeIn = estimateDistanceInches(result);
            aprilTagDistanceInches = rangeIn;
            // Best available tag ID: use fiducials list if present
            int tagId = getBestTagId(result);
            currentAprilTagID = tagId;


            boolean correctTag = (tagId == blueGoal || tagId == redGoal);
            boolean inRange = (rangeIn <= ASSIST_MAX_RANGE_IN);
            boolean driverIsTurning = Math.abs(driverTurn) > DRIVER_TURN_DEADZONE;

            // tx is horizontal offset in degrees
            double tx = result.getTx();

            // Offset compensation: aim for desiredTxDeg instead of 0
            double txError = tx - desiredTxDeg;

            if (correctTag && inRange && !driverIsTurning && Math.abs(txError) > TX_TOLERANCE_DEG) {
                // If it turns away from the tag, flip the sign:
                assistTurn = -txError * KP_TURN_FROM_TX;
                assistTurn = clip(assistTurn, -MAX_ASSIST_TURN, MAX_ASSIST_TURN);
                assistActive = true;
            }

            telemetry.addData("Tag ID", tagId);
            telemetry.addData("tx (deg)", tx);
            telemetry.addData("desiredTx (deg)", desiredTxDeg);
            telemetry.addData("txError (deg)", txError);
            telemetry.addData("Range (in)", rangeIn);
            telemetry.addData("InRange", inRange);
            telemetry.addData("CorrectTag", correctTag);
            telemetry.addData("AssistTurn", assistTurn);
            telemetry.addData("AssistActive", assistActive);

        } else {
            telemetry.addLine("No valid Limelight target.");
            currentAprilTagID = -1;
            aprilTagDistanceInches = 0.0;

        }

        return assistTurn;
    }

    // ------------------------------------------------------------
    // Distance estimate using your calibrator idea (ty + mount angle)
    // ------------------------------------------------------------
    // You MUST fill these with your real robot measurements.
    private double limelightMountAngleDegrees = 25.0;
    private double limelightLensHeightInches  = 10.5;
    private double goalHeightInches           = 5.75; // AprilTag center height

    private double estimateDistanceInches(LLResult result) {
        double ty = result.getTy();
        double angleToGoalRad = Math.toRadians(limelightMountAngleDegrees + ty);
        double distance = (goalHeightInches - limelightLensHeightInches) / Math.tan(angleToGoalRad);
        return Math.abs(distance);
    }

    // ------------------------------------------------------------
    // Pull best tag id from fiducials (AprilTags)
    // ------------------------------------------------------------
    private int getBestTagId(LLResult result) {
        try {
            List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
            if (tags != null && !tags.isEmpty()) {
                return tags.get(0).getFiducialId();
            }
        } catch (Exception ignored) {}
        return -1; // unknown
    }

    // ------------------------------------------------------------
    // Live tuning of desiredTxDeg
    // ------------------------------------------------------------
    private void handleOffsetButtons() {
        boolean dpadRightNow = gamepad1.dpad_right;
        boolean dpadLeftNow  = gamepad1.dpad_left;
        boolean aNow         = gamepad1.a;

        if (dpadRightNow && !prevDpadRight) {
            desiredTxDeg += 0.5; // step in degrees
        }
        if (dpadLeftNow && !prevDpadLeft) {
            desiredTxDeg -= 0.5;
        }
        if (aNow && !prevA) {
            desiredTxDeg = 0.0;
        }

        prevDpadRight = dpadRightNow;
        prevDpadLeft  = dpadLeftNow;
        prevA         = aNow;
    }

    // ------------------------------------------------------------
    // Mecanum drive helper
    // ------------------------------------------------------------
    private void mecanumDrive(double drive, double strafe, double turn) {
        double lf = drive + strafe + turn;
        double lb = drive - strafe + turn;
        double rf = drive - strafe - turn;
        double rb = drive + strafe - turn;

        double max = Math.max(1.0,
                Math.max(Math.abs(lf),
                        Math.max(Math.abs(lb),
                                Math.max(Math.abs(rf), Math.abs(rb)))));

        leftFront.setPower(lf / max);
        leftBack.setPower(lb / max);
        rightFront.setPower(rf / max);
        rightBack.setPower(rb / max);
    }

    private double clip(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }
}
