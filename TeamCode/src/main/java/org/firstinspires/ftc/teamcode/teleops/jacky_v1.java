package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.ArrayList;
import java.util.Comparator;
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


        private DcMotorEx motor_lf, motor_rf, motor_lb, motor_rb, shoot_motor, loader_motor, turret_motor;
        ArrayList<apriltag_data> apriltag_data_list = new ArrayList<>();
        private Limelight3A limelight;
        private double joystick_strafe_x, joystick_strafe_y, joystick_rotate_x, turret_angle;
        private boolean is_red_team = true, turret_is_recentering = false;


        @Override
        public void runOpMode()
        {
                init_hardware();

                update_team_color(true);

                waitForStart();

                while (opModeIsActive())
                {
                        run_loop();
                }
        }

        private void init_hardware()
        {
                final int LIMELIGHT_POLLRATE = 30;

                telemetry.setMsTransmissionInterval(11);

                motor_lf = hardwareMap.get(DcMotorEx.class, "motor_lf");
                motor_rf = hardwareMap.get(DcMotorEx.class, "motor_rf");
                motor_lb = hardwareMap.get(DcMotorEx.class, "motor_lb");
                motor_rb = hardwareMap.get(DcMotorEx.class, "motor_rb");
                shoot_motor = hardwareMap.get(DcMotorEx.class, "shoot_motor");
                loader_motor = hardwareMap.get(DcMotorEx.class, "loader_motor");

                motor_lf.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor_rf.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor_lb.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor_rb.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

                turret_motor = hardwareMap.get(DcMotorEx.class, "turret_motor");
                turret_motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                turret_motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                turret_motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

                motor_lf.setDirection(DcMotorSimple.Direction.REVERSE);
                motor_lb.setDirection(DcMotorSimple.Direction.REVERSE);

                shoot_motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                shoot_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                shoot_motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

                limelight = hardwareMap.get(Limelight3A.class, "limelight");
                limelight.setPollRateHz(LIMELIGHT_POLLRATE);
                limelight.pipelineSwitch(0);
                limelight.start();

                telemetry.addData("waiting for limelight...", "");
                while (!limelight.isConnected() && !isStopRequested());
                telemetry.clearAll();

                turret_angle = 0;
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

                        } else if (gamepad1.left_bumper)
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

                        } else if (gamepad1.left_bumper)
                        {
                                is_red_team = false;
                        }
                }
        }

        private void update_robot_movement()
        {
                final double rotate_speed = 0.8;

                double x = joystick_strafe_x;
                double y = -joystick_strafe_y;

                // Translation (polar trig)
                double speed = Math.min(1.0, Math.hypot(x, y));
                double angle = Math.atan2(y, x) - (Math.PI / 4.0);

                // Rotation
                double turn = joystick_rotate_x * rotate_speed;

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

                if (gamepad1.rightBumperWasPressed())
                {
                        is_in_shoot_mode = true;

                        shoot_mode_timer.reset();
                }

                if (shoot_mode_timer.seconds() >= SHOOT_MODE_TIME)
                {
                        is_in_shoot_mode = false;
                }
        }

        private void update_shooter_and_loader_motor()
        {
                final double TARGET_SHOOT_VELOCITY = 1800.0;
                final double READY_TOLERANCE_TPS = 40.0;
                final double LOADER_POWER = 1.0;

                if (!is_in_shoot_mode)
                {
                        loader_motor.setPower(0.0);
                        shoot_motor.setPower(0.0);

                        return;
                }

                shoot_motor.setVelocity(TARGET_SHOOT_VELOCITY);

                double actual_velocity = shoot_motor.getVelocity();
                boolean is_at_speed = Math.abs(TARGET_SHOOT_VELOCITY - actual_velocity) <= READY_TOLERANCE_TPS;

                if (is_at_speed)
                {
                        loader_motor.setPower(LOADER_POWER);
                }
                else
                {
                        loader_motor.setPower(0.0);
                }
        }

        private void update_limelight_vision() // not tested yet
        {
                final boolean DEBUG = true;
                final double FLIPPED_ROLL_THRESHOLD_DEG = 90.0;

                apriltag_data_list.clear();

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

                if (DEBUG) telemetry.addData("apriltags found :- ", fiducials.size());

                for (LLResultTypes.FiducialResult current_apriltag : fiducials)
                {
                        Pose3D target_pose = current_apriltag.getTargetPoseCameraSpace();

                        if (target_pose != null && target_pose.getOrientation() != null)
                        {
                                double roll_deg = target_pose.getOrientation().getRoll(AngleUnit.DEGREES);

                                if (Math.abs(roll_deg) > FLIPPED_ROLL_THRESHOLD_DEG)
                                {
                                        if (DEBUG) telemetry.addData(
                                                "skipped flipped tag_id :- " + current_apriltag.getFiducialId(),
                                                "roll: %.1f°",
                                                roll_deg
                                        );

                                        continue;
                                }
                        }

                        apriltag_data new_apriltag_data = new apriltag_data(
                                current_apriltag.getFiducialId(),
                                current_apriltag.getTargetXDegrees(),
                                current_apriltag.getTargetYDegrees(),
                                true
                        );

                        final Boolean apriltag_is_red_team = new_apriltag_data.is_red_team();

                        if (apriltag_is_red_team == null || is_red_team != apriltag_is_red_team) continue;

                        apriltag_data_list.add(new_apriltag_data);

                        if (DEBUG) telemetry.addData(
                                "tag_id :- " + new_apriltag_data.id,
                                "tx: %.1f° | ty: %.1f°",
                                new_apriltag_data.tx, new_apriltag_data.ty
                        );
                }

                if (!apriltag_data_list.isEmpty())
                {
                        apriltag_data_list.sort(Comparator.comparingDouble(apriltag_data::get_abs_tx));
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
                final double TURRET_KP = 0.011;
                final double TURRET_KD = 0.0018;
                final double TURRET_STICTION_FF = 0.022;
                final double STICTION_SMOOTH_DEG = 4.0;
                final double MAX_TURRET_POWER = 0.18;
                final double SEARCH_ROTATE_SPEED = 0.18;
                final double AIM_STOP_DEADBAND_DEG = 0.9;
                final double AIM_WAKE_DEADBAND_DEG = 1.8;
                final double ERROR_FILTER_ALPHA = 0.55;
                final double DERIV_FILTER_ALPHA = 0.30;
                final double TURRET_DIRECTION_SIGN = -1.0;
                final double MAX_ANGLE_ERROR_DEG = 1.0;
                final double MIN_DT_SEC = 0.005;
                final double MAX_DT_SEC = 0.1;

                long current_time_ns = System.nanoTime();
                double dt_sec = MIN_DT_SEC;

                if (prev_turret_time_ns != 0)
                {
                        double raw_dt_sec = (current_time_ns - prev_turret_time_ns) / 1_000_000_000.0;
                        dt_sec = Math.max(MIN_DT_SEC, Math.min(MAX_DT_SEC, raw_dt_sec));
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
                                turret_motor.setPower(0.0);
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

                                double rotate_power = -Math.signum(turret_angle) * SEARCH_ROTATE_SPEED;
                                turret_motor.setPower(rotate_power);
                                return;
                        }
                }

                if (no_apriltags)
                {
                        turret_is_locked = false;
                        turret_has_filter_seed = false;
                        turret_filtered_deriv = 0.0;
                        turret_motor.setPower(0.0);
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
                                turret_motor.setPower(0.0);
                                return;
                        }
                }
                else if (abs_err <= AIM_STOP_DEADBAND_DEG)
                {
                        turret_is_locked = true;
                        turret_prev_signed_error = signed_err;
                        turret_filtered_deriv = 0.0;
                        turret_motor.setPower(0.0);
                        return;
                }

                double raw_deriv = (signed_err - turret_prev_signed_error) / dt_sec;
                turret_prev_signed_error = signed_err;
                turret_filtered_deriv = (DERIV_FILTER_ALPHA * raw_deriv)
                        + ((1.0 - DERIV_FILTER_ALPHA) * turret_filtered_deriv);

                double p_term = signed_err * TURRET_KP;
                double d_term = turret_filtered_deriv * TURRET_KD;
                double smooth_ff = TURRET_STICTION_FF * Math.tanh(signed_err / STICTION_SMOOTH_DEG);

                double raw_power = p_term + d_term + smooth_ff;
                double turn_power = Math.max(-MAX_TURRET_POWER, Math.min(MAX_TURRET_POWER, raw_power));

                if ((turret_angle >= MAX_TURRET_ANGLE && turn_power > 0.0)
                        || (turret_angle <= -MAX_TURRET_ANGLE && turn_power < 0.0))
                {
                        turret_motor.setPower(0.0);
                        return;
                }

                turret_motor.setPower(turn_power);
        }

        private void update_telemetry_display()
        {
                final int shoot_motor_speed_percent = (int) (shoot_motor.getPower() * 100);
                final String team_color = is_red_team ? "red" : "blue";

                telemetry.addData("team_color :- ", team_color);
                telemetry.addData("joystick_strafe.x :- ", joystick_strafe_x);
                telemetry.addData("joystick_strafe.y :- ", joystick_strafe_y);
                telemetry.addData("joystick_rotate.x :- ", joystick_rotate_x);
                telemetry.addData("shooter_motor_usage_speed (%) :- ", shoot_motor_speed_percent);

                telemetry.update();
        }
}
