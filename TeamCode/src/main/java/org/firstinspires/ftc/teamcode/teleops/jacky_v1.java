package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.apriltag_data;

import java.util.ArrayList;
import java.util.List;

@TeleOp(name = "jacky V1", group = "teleops")
public class jacky_v1 extends LinearOpMode
{
        final double MAX_TURRET_ANGLE = 355;
        final double SHOOT_MODE_TIME = 3;

        private long prev_turret_time_ns = 0;
        private boolean turret_is_locked = false;
        private boolean turret_has_filter_seed = false;
        private double turret_filtered_error = 0.0;
        private double turret_prev_signed_error = 0.0;
        private double turret_filtered_deriv = 0.0;

        private boolean is_in_shoot_mode = false;
        private final ElapsedTime shoot_mode_timer = new ElapsedTime();

        private DcMotorEx motor_lf, motor_rf, motor_lb, motor_rb, shoot_motor, loader_motor, turret_motor, intake_motor;
        ArrayList<apriltag_data> apriltag_data_list = new ArrayList<>();
        private Limelight3A limelight;

        private double joystick_strafe_x, joystick_strafe_y, joystick_rotate_x, turret_angle;
        private boolean is_red_team = false, turret_is_recentering = false;

        @Override
        public void runOpMode()
        {
                init_hardware();
                update_team_color(true);
                waitForStart();
                start_hardware();

                while (opModeIsActive())
                {
                        run_loop();
                }

                stop_all_motors();

                if (limelight != null)
                {
                        limelight.stop();
                }
        }

        private void init_hardware()
        {
                final boolean TO_IMPLEMENT_LIMELIGHT = true;
                final int LIMELIGHT_POLLRATE = 100;
                final int LIMELIGHT_PIPELINE = 2;
                final int TELEMETRY_INTERVAL_MS = 50;

                final double SHOOT_PID_P = 16.0;
                final double SHOOT_PID_I = 0.0;
                final double SHOOT_PID_D = 0.0;
                final double SHOOT_PID_F = 13.5;

                final double TURRET_HARDWARE_BRAKE_P = 28.0;
                final double TURRET_HARDWARE_BRAKE_I = 0.2;
                final double TURRET_HARDWARE_BRAKE_D = 4.0;
                final double TURRET_HARDWARE_BRAKE_F = 12.5;

                telemetry.setAutoClear(true);
                telemetry.setMsTransmissionInterval(TELEMETRY_INTERVAL_MS);

                motor_lf = hardwareMap.get(DcMotorEx.class, "motor_lf");
                motor_rf = hardwareMap.get(DcMotorEx.class, "motor_rf");
                motor_lb = hardwareMap.get(DcMotorEx.class, "motor_lb");
                motor_rb = hardwareMap.get(DcMotorEx.class, "motor_rb");

                shoot_motor = hardwareMap.get(DcMotorEx.class, "shoot_motor");
                intake_motor = hardwareMap.get(DcMotorEx.class, "intake_motor");
                loader_motor = hardwareMap.get(DcMotorEx.class, "intake2_motor");
                turret_motor = hardwareMap.get(DcMotorEx.class, "turret_motor");

                motor_lf.setDirection(DcMotorSimple.Direction.REVERSE);
                motor_rf.setDirection(DcMotorSimple.Direction.FORWARD);
                motor_lb.setDirection(DcMotorSimple.Direction.REVERSE);
                motor_rb.setDirection(DcMotorSimple.Direction.FORWARD);

                shoot_motor.setDirection(DcMotorSimple.Direction.REVERSE);
                intake_motor.setDirection(DcMotorSimple.Direction.REVERSE);
                loader_motor.setDirection(DcMotorSimple.Direction.REVERSE);
                turret_motor.setDirection(DcMotorSimple.Direction.FORWARD);

                motor_lf.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor_rf.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor_lb.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor_rb.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

                motor_lf.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                motor_rf.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                motor_lb.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                motor_rb.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

                shoot_motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                shoot_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                shoot_motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                shoot_motor.setPIDFCoefficients(
                        DcMotor.RunMode.RUN_USING_ENCODER,
                        new PIDFCoefficients(SHOOT_PID_P, SHOOT_PID_I, SHOOT_PID_D, SHOOT_PID_F)
                );

                intake_motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                intake_motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

                loader_motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                loader_motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

                turret_motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                turret_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                turret_motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                turret_motor.setPIDFCoefficients(
                        DcMotor.RunMode.RUN_USING_ENCODER,
                        new PIDFCoefficients(
                                TURRET_HARDWARE_BRAKE_P,
                                TURRET_HARDWARE_BRAKE_I,
                                TURRET_HARDWARE_BRAKE_D,
                                TURRET_HARDWARE_BRAKE_F
                        )
                );

                limelight = hardwareMap.get(Limelight3A.class, "limelight");
                limelight.setPollRateHz(LIMELIGHT_POLLRATE);
                limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
                limelight.start();

                if (TO_IMPLEMENT_LIMELIGHT)
                {
                        telemetry.addData("waiting for limelight...", "");
                        telemetry.update();

                        while (!limelight.isConnected() && !isStopRequested());
                }

                telemetry.clearAll();
                turret_angle = 0.0;
                stop_all_motors();
        }

        private void start_hardware()
        {
                final double INTAKE_POWER = 1.0;

                intake_motor.setPower(INTAKE_POWER);
                loader_motor.setPower(0.0);
        }

        private void stop_all_motors()
        {
                motor_lf.setPower(0.0);
                motor_rf.setPower(0.0);
                motor_lb.setPower(0.0);
                motor_rb.setPower(0.0);
                shoot_motor.setPower(0.0);
                intake_motor.setPower(0.0);
                loader_motor.setPower(0.0);
                turret_motor.setPower(0.0);
        }

        private void run_loop()
        {
                update_team_color(false);
                update_gamepad_values();
                update_robot_movement();
                update_shoot_mode_trigger();
                update_shooter_and_loader_motor();
                update_limelight_vision();
                update_turret_angle();
                update_turret_position();
                update_telemetry_display();
        }

        private void update_gamepad_values()
        {
                joystick_strafe_x = gamepad1.left_stick_x;
                joystick_strafe_y = gamepad1.left_stick_y;
                joystick_rotate_x = gamepad1.right_stick_x;
        }

        private void update_team_color(boolean to_wait)
        {
                if (!to_wait)
                {
                        if (!gamepad1.back) return;

                        if (gamepad1.right_bumper)
                        {
                                is_red_team = true;
                        }
                        else if (gamepad1.left_bumper)
                        {
                                is_red_team = false;
                        }

                        return;
                }

                while (!opModeIsActive() && !isStopRequested())
                {
                        if (gamepad1.right_bumper)
                        {
                                is_red_team = true;
                        }
                        else if (gamepad1.left_bumper)
                        {
                                is_red_team = false;
                        }

                        telemetry.addData("TEAM COLOR (RB=red / LB=blue) :- ", is_red_team ? "RED" : "BLUE");
                        telemetry.addData("Limelight :- ", limelight.isConnected() ? "CONNECTED (Pipe 2)" : "DISCONNECTED");
                        telemetry.update();
                }
        }

        private void update_robot_movement()
        {
                final double ROTATE_SPEED = 0.8;

                double x = joystick_strafe_x;
                double y = joystick_strafe_y;

                // Translation (polar trig)
                double speed = Math.min(1.0, Math.hypot(x, y));
                double angle = Math.atan2(y, x) - (Math.PI / 4.0);

                // Rotation
                double turn = joystick_rotate_x * ROTATE_SPEED;

                double base_lf_rb = speed * Math.cos(angle) * Math.sqrt(2.0);
                double base_rf_lb = speed * Math.sin(angle) * Math.sqrt(2.0);

                double lf = base_lf_rb + turn;
                double rf = base_rf_lb - turn;
                double lb = base_rf_lb + turn;
                double rb = base_lf_rb - turn;

                double max = Math.max(
                        Math.max(Math.abs(lf), Math.abs(rf)),
                        Math.max(Math.abs(lb), Math.abs(rb))
                );

                if (max > 1.0)
                {
                        lf /= max;
                        rf /= max;
                        lb /= max;
                        rb /= max;
                }

                motor_lf.setPower(lf);
                motor_rf.setPower(rf);
                motor_lb.setPower(lb);
                motor_rb.setPower(rb);
        }

        private void update_shoot_mode_trigger()
        {
                final double TRIGGER_DEADZONE = 0.15;

                if (gamepad1.back) return;

                if (gamepad1.rightBumperWasPressed() || gamepad1.right_trigger > TRIGGER_DEADZONE)
                {
                        is_in_shoot_mode = true;
                        shoot_mode_timer.reset();
                }

                if (is_in_shoot_mode && shoot_mode_timer.seconds() >= SHOOT_MODE_TIME)
                {
                        is_in_shoot_mode = false;
                }
        }

        private void update_shooter_and_loader_motor()
        {
                final double TARGET_SHOOT_VELOCITY = 1350.0;
                final double IDLE_SHOOT_VELOCITY = 1100.0;
                final double INTAKE_POWER = 1.0;
                final double LOADER_PUSH_POWER = 1.0;
                final double SPINUP_DELAY_SEC = 0.35;

                if (gamepad1.b)
                {
                        intake_motor.setPower(-INTAKE_POWER);
                }
                else
                {
                        intake_motor.setPower(INTAKE_POWER);
                }

                if (is_in_shoot_mode)
                {
                        shoot_motor.setVelocity(TARGET_SHOOT_VELOCITY);
                }
                else
                {
                        shoot_motor.setVelocity(IDLE_SHOOT_VELOCITY);
                }

                if (gamepad1.b)
                {
                        loader_motor.setPower(-LOADER_PUSH_POWER);
                }
                else if (gamepad1.y)
                {
                        loader_motor.setPower(LOADER_PUSH_POWER);
                }
                else if (is_in_shoot_mode && shoot_mode_timer.seconds() >= SPINUP_DELAY_SEC)
                {
                        loader_motor.setPower(LOADER_PUSH_POWER);
                }
                else
                {
                        loader_motor.setPower(0.0);
                }
        }

        private void update_limelight_vision()
        {
                final boolean DEBUG = true;
                final int RED_MIN_TAG_ID = 30;
                final int RED_MAX_TAG_ID = 37;
                final int BLUE_MIN_TAG_ID = 38;
                final int BLUE_MAX_TAG_ID = 45;

                apriltag_data_list.clear();

                if (limelight == null || !limelight.isConnected())
                {
                        return;
                }

                LLResult limelight_result = limelight.getLatestResult();

                if (limelight_result == null || !limelight_result.isValid())
                {
                        return;
                }

                List<LLResultTypes.FiducialResult> fiducials = limelight_result.getFiducialResults();

                if (fiducials == null || fiducials.isEmpty())
                {
                        return;
                }

                if (DEBUG) telemetry.addData("apriltags_seen :- ", fiducials.size());

                for (LLResultTypes.FiducialResult current_apriltag : fiducials)
                {
                        int tag_id = current_apriltag.getFiducialId();
                        double tag_tx = current_apriltag.getTargetXDegrees();
                        double tag_ty = current_apriltag.getTargetYDegrees();

                        Boolean tag_is_red = null;

                        if (tag_id >= RED_MIN_TAG_ID && tag_id <= RED_MAX_TAG_ID)
                        {
                                tag_is_red = true;
                        }
                        else if (tag_id >= BLUE_MIN_TAG_ID && tag_id <= BLUE_MAX_TAG_ID)
                        {
                                tag_is_red = false;
                        }

                        if (tag_is_red == null || tag_is_red != is_red_team)
                        {
                                if (DEBUG) telemetry.addData(
                                        "skipped_tag :- " + tag_id,
                                        "raw_tx: %.1f° | my_team: %s",
                                        tag_tx,
                                        is_red_team ? "RED" : "BLUE"
                                );

                                continue;
                        }

                        apriltag_data new_apriltag_data = new apriltag_data(
                                tag_id,
                                tag_tx,
                                tag_ty,
                                true
                        );

                        apriltag_data_list.add(new_apriltag_data);

                        if (DEBUG) telemetry.addData(
                                "tracking_tag :- " + tag_id,
                                "raw_tx: %.1f° | obj_tx: %.1f°",
                                tag_tx,
                                new_apriltag_data.tx
                        );
                }

                if (apriltag_data_list.size() > 1)
                {
                        apriltag_data_list.sort((a, b) -> Double.compare(Math.abs(a.tx), Math.abs(b.tx)));
                }
        }

        private void update_turret_angle()
        {
                final double FULL_ROTATION_TICKS = 800.0;
                final double FULL_ROTATION_DEG = 360.0;

                turret_angle = ((double) turret_motor.getCurrentPosition() / FULL_ROTATION_TICKS) * FULL_ROTATION_DEG;
        }

        private void update_turret_position()
        {
                final double AIM_OFFSET_DEG = 0.0;
                final double TURRET_MAX_VEL_TPS = 210.0;
                final double TURRET_KP_VEL = 48.0;
                final double BRAKE_DECEL_ZONE_DEG = 5.5;
                final double TURRET_MIN_CREEP_TPS = 12.0;
                final double TURRET_KD_BRAKE = 2.4;
                final double SEARCH_ROTATE_VEL_TPS = 180.0;
                final double AIM_STOP_DEADBAND_DEG = 0.55;
                final double AIM_WAKE_DEADBAND_DEG = 0.75;
                final double ERROR_FILTER_ALPHA = 1.00;
                final double DERIV_FILTER_ALPHA = 0.50;
                final double TURRET_DIRECTION_SIGN = -1.0;
                final double MAX_ANGLE_ERROR_DEG = 1.0;
                final double MIN_DT_SEC = 0.005;
                final double MAX_DT_SEC = 0.1;

                long current_time_ns = System.nanoTime();
                double dt_sec = MIN_DT_SEC;

                if (prev_turret_time_ns != 0)
                {
                        double raw_dt_sec = (current_time_ns - prev_turret_time_ns) / 1_000_000_000.0;
                        dt_sec = Range.clip(raw_dt_sec, MIN_DT_SEC, MAX_DT_SEC);
                }

                prev_turret_time_ns = current_time_ns;

                boolean no_apriltags = apriltag_data_list.isEmpty();
                double absolute_turret_angle = Math.abs(turret_angle);

                if (no_apriltags && absolute_turret_angle >= MAX_TURRET_ANGLE)
                {
                        turret_is_recentering = true;
                }

                if (turret_is_recentering)
                {
                        if (!no_apriltags || absolute_turret_angle <= MAX_ANGLE_ERROR_DEG)
                        {
                                turret_motor.setVelocity(0.0);
                                turret_is_recentering = false;

                                if (no_apriltags)
                                {
                                        turret_is_locked = false;
                                        turret_has_filter_seed = false;
                                        turret_filtered_deriv = 0.0;
                                        return;
                                }
                        }
                        else
                        {
                                turret_is_locked = false;
                                turret_has_filter_seed = false;
                                turret_filtered_deriv = 0.0;

                                double rotate_vel_tps = -Math.signum(turret_angle) * SEARCH_ROTATE_VEL_TPS;
                                turret_motor.setVelocity(rotate_vel_tps);
                                return;
                        }
                }

                if (no_apriltags)
                {
                        turret_is_locked = false;
                        turret_has_filter_seed = false;
                        turret_filtered_deriv = 0.0;
                        turret_motor.setVelocity(0.0);
                        return;
                }

                apriltag_data current_apriltag = apriltag_data_list.get(0);
                double raw_yaw_error_deg = current_apriltag.tx + AIM_OFFSET_DEG;

                if (!turret_has_filter_seed)
                {
                        turret_filtered_error = raw_yaw_error_deg;
                        turret_prev_signed_error = turret_filtered_error * TURRET_DIRECTION_SIGN;
                        turret_filtered_deriv = 0.0;
                        turret_has_filter_seed = true;
                }
                else
                {
                        turret_filtered_error = (ERROR_FILTER_ALPHA * raw_yaw_error_deg)
                                + ((1.0 - ERROR_FILTER_ALPHA) * turret_filtered_error);
                }

                double abs_err = Math.abs(turret_filtered_error);
                double signed_err = turret_filtered_error * TURRET_DIRECTION_SIGN;

                if (turret_is_locked)
                {
                        if (abs_err > AIM_WAKE_DEADBAND_DEG)
                        {
                                turret_is_locked = false;
                        }
                        else
                        {
                                turret_prev_signed_error = signed_err;
                                turret_filtered_deriv = 0.0;
                                turret_motor.setVelocity(0.0);
                                return;
                        }
                }
                else if (abs_err <= AIM_STOP_DEADBAND_DEG)
                {
                        turret_is_locked = true;
                        turret_prev_signed_error = signed_err;
                        turret_filtered_deriv = 0.0;
                        turret_motor.setVelocity(0.0);
                        return;
                }

                double raw_deriv = (signed_err - turret_prev_signed_error) / dt_sec;
                turret_prev_signed_error = signed_err;
                turret_filtered_deriv = (DERIV_FILTER_ALPHA * raw_deriv)
                        + ((1.0 - DERIV_FILTER_ALPHA) * turret_filtered_deriv);

                double base_speed_tps;

                if (abs_err >= BRAKE_DECEL_ZONE_DEG)
                {
                        base_speed_tps = Math.min(abs_err * TURRET_KP_VEL, TURRET_MAX_VEL_TPS);
                }
                else
                {
                        double zone_ratio = (abs_err - AIM_STOP_DEADBAND_DEG)
                                / Math.max(BRAKE_DECEL_ZONE_DEG - AIM_STOP_DEADBAND_DEG, 0.5);
                        zone_ratio = Range.clip(zone_ratio, 0.0, 1.0);

                        double zone_top_vel = Math.min(BRAKE_DECEL_ZONE_DEG * TURRET_KP_VEL, TURRET_MAX_VEL_TPS);
                        base_speed_tps = TURRET_MIN_CREEP_TPS + ((zone_top_vel - TURRET_MIN_CREEP_TPS) * zone_ratio);
                }

                double signed_vel = Math.copySign(base_speed_tps, signed_err)
                        + (turret_filtered_deriv * TURRET_KD_BRAKE);
                double target_vel_tps = Range.clip(signed_vel, -TURRET_MAX_VEL_TPS, TURRET_MAX_VEL_TPS);

                int current_ticks = turret_motor.getCurrentPosition();
                final int TURRET_MIN_TICKS = -800;
                final int TURRET_MAX_TICKS = 800;

                if ((current_ticks <= TURRET_MIN_TICKS && target_vel_tps < 0.0)
                        || (current_ticks >= TURRET_MAX_TICKS && target_vel_tps > 0.0)
                        || (turret_angle <= -MAX_TURRET_ANGLE && target_vel_tps < 0.0)
                        || (turret_angle >= MAX_TURRET_ANGLE && target_vel_tps > 0.0))
                {
                        turret_motor.setVelocity(0.0);
                        return;
                }

                turret_motor.setVelocity(target_vel_tps);
        }

        private void update_telemetry_display()
        {
                final String team_color = is_red_team ? "RED" : "BLUE";

                telemetry.addData("team_color :- ", team_color);
                telemetry.addData("shoot_mode :- ", is_in_shoot_mode);
                telemetry.addData("shoot_vel (tps) :- ", "%.0f", shoot_motor.getVelocity());
                telemetry.addData("loader_power :- ", "%.2f", loader_motor.getPower());
                telemetry.addData("turret_angle / ticks :- ", "%.1f° / %d", turret_angle, turret_motor.getCurrentPosition());
                telemetry.addData("turret_vel (tps) :- ", "%.0f", turret_motor.getVelocity());
                telemetry.addData("tracked_tags :- ", apriltag_data_list.size());
                telemetry.update();
        }
}
